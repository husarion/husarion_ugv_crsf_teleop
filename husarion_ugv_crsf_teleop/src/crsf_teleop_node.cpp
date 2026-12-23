// Copyright 2026 Husarion S.A.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "husarion_ugv_crsf_teleop/crsf_teleop_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace husarion_ugv_crsf_teleop
{
namespace
{

constexpr double kRequestedEStopThreshold = 0.5;
constexpr double kSendCmdVelThreshold = -0.5;
constexpr double kSrvMsgThreshold = 0.5;

constexpr uint8_t kLinkQualityVeryLowThreshold = 15;
constexpr uint8_t kLinkQualityLowThreshold = 30;

constexpr double kPadDeadzone = 0.02;

constexpr std::size_t kSpeedPresetsCount = 3;

// RC remote stick to channel mapping (0-based)
// The receiver sends RC frames at the radio packet rate (up to 1000 Hz with ELRS). Only the
// newest frame read in each period is handled, which limits publishing to 50 Hz.
constexpr auto kSerialPollPeriod = std::chrono::milliseconds(20);
constexpr auto kSerialReopenPeriod = std::chrono::seconds(2);
constexpr auto kEStopRepublishPeriod = std::chrono::seconds(1);
constexpr auto kServiceRequestTimeout = std::chrono::seconds(10);
constexpr auto kTelemetryPeriod = std::chrono::seconds(1);
// Telemetry stops when the battery state gets older than this, so the remote control shows the
// sensors as lost instead of a stale value
constexpr auto kBatteryStateTimeout = std::chrono::seconds(5);
// Robot e-stop state, sent as the flight mode text
constexpr const char * kEStopMode = "E-STOP";
constexpr const char * kReadyMode = "READY";

rcl_interfaces::msg::ParameterDescriptor Describe(const std::string & description)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  descriptor.read_only = true;
  return descriptor;
}

rcl_interfaces::msg::ParameterDescriptor DescribeChannel(const std::string & description)
{
  auto descriptor = Describe(description);
  rcl_interfaces::msg::IntegerRange range;
  range.from_value = 1;
  range.to_value = crsf::kRcChannelsCount;
  range.step = 1;
  descriptor.integer_range.push_back(range);
  return descriptor;
}

rcl_interfaces::msg::ParameterDescriptor DescribeSpeedPresets(const std::string & description)
{
  auto descriptor = Describe(description);
  rcl_interfaces::msg::FloatingPointRange range;
  range.from_value = 0.0;
  range.to_value = 10.0;
  descriptor.floating_point_range.push_back(range);
  return descriptor;
}

// Name of the parameter selecting the interface of an auxiliary RC channel (1-based)
std::string AuxChannelParameterName(std::size_t channel)
{
  return "aux_channels.ch" + std::to_string(channel);
}

std::string ToHex(uint8_t value)
{
  char buffer[5];
  std::snprintf(buffer, sizeof(buffer), "0x%02X", value);
  return buffer;
}

}  // namespace

CrsfTeleopNode::CrsfTeleopNode(const rclcpp::NodeOptions & options)
: Node("crsf_teleop", options), parser_([this](const crsf::Message & msg) { HandleMessage(msg); })
{
  DeclareParameters();

  port_ = get_parameter("port").as_string();
  baud_ = static_cast<int>(get_parameter("baud").as_int());
  cmd_vel_stamped_ = get_parameter("cmd_vel_stamped").as_bool();
  enable_cmd_vel_silence_switch_ = get_parameter("enable_cmd_vel_silence_switch").as_bool();
  linear_speed_presets_ = get_parameter("linear_speed_presets").as_double_array();
  angular_speed_presets_ = get_parameter("angular_speed_presets").as_double_array();
  linear_velocity_channel_idx_ = GetChannelIndexParameter("linear_velocity_channel");
  angular_velocity_channel_idx_ = GetChannelIndexParameter("angular_velocity_channel");
  e_stop_channel_idx_ = GetChannelIndexParameter("e_stop_channel");
  cmd_vel_silence_channel_idx_ = GetChannelIndexParameter("cmd_vel_silence_channel");
  speed_preset_channel_idx_ = GetChannelIndexParameter("speed_preset_channel");

  if (
    linear_speed_presets_.size() != kSpeedPresetsCount ||
    angular_speed_presets_.size() != kSpeedPresetsCount) {
    throw std::invalid_argument("Speed presets must be a list of 3 values");
  }
  if (!SerialPort::IsBaudSupported(baud_)) {
    throw std::invalid_argument("Unsupported baud rate: " + std::to_string(baud_));
  }

  const auto reliable_qos = rclcpp::QoS(1).reliable().durability_volatile();
  const auto cmd_vel_topic = get_parameter("cmd_vel_topic").as_string();
  if (cmd_vel_stamped_) {
    cmd_vel_stamped_pub_ =
      create_publisher<geometry_msgs::msg::TwistStamped>(cmd_vel_topic, reliable_qos);
  } else {
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, reliable_qos);
  }
  link_status_pub_ =
    create_publisher<husarion_ugv_crsf_interfaces::msg::LinkStatus>("link_status", reliable_qos);

  e_stop_trigger_client_ = create_client<std_srvs::srv::Trigger>("hardware/e_stop_trigger");
  e_stop_reset_client_ = create_client<std_srvs::srv::Trigger>("hardware/e_stop_reset");

  CreateAuxChannelInterfaces();

  TryOpenSerial();
  serial_timer_ = create_wall_timer(kSerialPollPeriod, [this]() { SerialTimerCallback(); });

  if (get_parameter("e_stop_republish").as_bool()) {
    e_stop_republish_timer_ =
      create_wall_timer(kEStopRepublishPeriod, [this]() { EStopRepublishTimerCallback(); });
  }

  send_telemetry_ = get_parameter("send_telemetry").as_bool();
  robot_name_ = get_parameter("robot_name").as_string();
  if (send_telemetry_) {
    battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      "battery/battery_status", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) { BatteryStateCallback(msg); });
    e_stop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "hardware/e_stop", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      [this](const std_msgs::msg::Bool::SharedPtr msg) { EStopStateCallback(msg); });
    telemetry_timer_ = create_wall_timer(kTelemetryPeriod, [this]() { TelemetryTimerCallback(); });
  }
}

void CrsfTeleopNode::DeclareParameters()
{
  declare_parameter("port", "/dev/ttyUSB0", Describe("CRSF receiver serial port"));
  declare_parameter("baud", 576000, Describe("CRSF receiver baud rate"));
  declare_parameter(
    "cmd_vel_stamped", false, Describe("Publish cmd_vel as TwistStamped instead of Twist"));
  declare_parameter("cmd_vel_topic", "cmd_vel", Describe("Topic to publish cmd_vel messages to"));
  declare_parameter(
    "e_stop_republish", false, Describe("Rebroadcast asserted e-stop signal once per second"));
  declare_parameter(
    "send_telemetry", false,
    Describe(
      "Send robot battery and e-stop state to the remote control as CRSF telemetry, and answer "
      "device pings"));
  declare_parameter(
    "robot_name", "husarion_ugv",
    Describe("Robot name sent to the remote control in answer to a device ping"));
  declare_parameter(
    "enable_cmd_vel_silence_switch", false,
    Describe("Enable cmd_vel silence switch allowing other nodes to take control"));
  declare_parameter(
    "linear_speed_presets", std::vector<double>{0.5, 1.0, 2.0},
    DescribeSpeedPresets("Selectable robot maximum linear speed for cmd_vel"));
  declare_parameter(
    "angular_speed_presets", std::vector<double>{0.5, 1.0, 2.0},
    DescribeSpeedPresets("Selectable robot maximum angular speed for cmd_vel"));
  declare_parameter(
    "linear_velocity_channel", 2,
    DescribeChannel("RC channel (1-based) of the linear velocity stick (right vertical on TX16S)"));
  declare_parameter(
    "angular_velocity_channel", 4,
    DescribeChannel(
      "RC channel (1-based) of the angular velocity stick (left horizontal on TX16S)"));
  declare_parameter(
    "e_stop_channel", 5,
    DescribeChannel("RC channel (1-based) of the emergency stop switch (SF on TX16S)"));
  declare_parameter(
    "cmd_vel_silence_channel", 7,
    DescribeChannel("RC channel (1-based) of the cmd_vel silence switch (SA on TX16S)"));
  declare_parameter(
    "speed_preset_channel", 11,
    DescribeChannel("RC channel (1-based) of the tri-state speed preset switch (SG on TX16S)"));

  for (std::size_t channel = 1; channel <= crsf::kRcChannelsCount; ++channel) {
    auto descriptor = Describe(
      "Interface of auxiliary RC channel " + std::to_string(channel) +
      ", empty string leaves the channel unused");
    descriptor.additional_constraints = "One of: set_bool, trigger, empty, float, bool";
    declare_parameter(AuxChannelParameterName(channel), "", descriptor);
  }
}

std::size_t CrsfTeleopNode::GetChannelIndexParameter(const std::string & name)
{
  // Parameters use 1-based channel numbers, the range is enforced by the descriptor
  return static_cast<std::size_t>(get_parameter(name).as_int() - 1);
}

void CrsfTeleopNode::CheckAuxChannelIsFree(std::size_t idx, const std::string & name) const
{
  const std::array<std::pair<const char *, std::size_t>, 4> control_channels{{
    {"linear_velocity_channel", linear_velocity_channel_idx_},
    {"angular_velocity_channel", angular_velocity_channel_idx_},
    {"e_stop_channel", e_stop_channel_idx_},
    {"speed_preset_channel", speed_preset_channel_idx_},
  }};

  for (const auto & [control_name, control_idx] : control_channels) {
    if (idx == control_idx) {
      throw std::invalid_argument(
        "Parameter '" + name + "' uses channel " + std::to_string(idx + 1) +
        ", which is already assigned to '" + control_name + "'");
    }
  }
  // The silence channel is free for other uses while the silence switch is disabled
  if (enable_cmd_vel_silence_switch_ && idx == cmd_vel_silence_channel_idx_) {
    throw std::invalid_argument(
      "Parameter '" + name + "' uses channel " + std::to_string(idx + 1) +
      ", which is already assigned to 'cmd_vel_silence_channel'");
  }
}

void CrsfTeleopNode::CreateAuxChannelInterfaces()
{
  for (std::size_t idx = 0; idx < crsf::kRcChannelsCount; ++idx) {
    const auto name = AuxChannelParameterName(idx + 1);
    const auto interface = get_parameter(name).as_string();
    if (interface.empty()) {
      continue;
    }
    CheckAuxChannelIsFree(idx, name);

    // The interface name doubles as the topic or service name suffix
    const auto topic = "crsf_channel" + std::to_string(idx + 1) + "/" + interface;
    if (interface == "set_bool") {
      setbool_channels_.push_back(
        {idx, create_client<std_srvs::srv::SetBool>(topic), std::nullopt});
    } else if (interface == "trigger") {
      trigger_channels_.push_back(
        {idx, create_client<std_srvs::srv::Trigger>(topic), std::nullopt});
    } else if (interface == "empty") {
      empty_channels_.push_back({idx, create_client<std_srvs::srv::Empty>(topic), std::nullopt});
    } else if (interface == "float") {
      float_channels_.push_back({idx, create_publisher<std_msgs::msg::Float32>(topic, 10)});
    } else if (interface == "bool") {
      bool_channels_.push_back({idx, create_publisher<std_msgs::msg::Bool>(topic, 10)});
    } else {
      throw std::invalid_argument(
        "Parameter '" + name + "' has unknown value '" + interface +
        "', expected one of: set_bool, trigger, empty, float, bool");
    }
  }
}

void CrsfTeleopNode::TryOpenSerial()
{
  last_open_attempt_ = std::chrono::steady_clock::now();
  try {
    serial_.Open(port_, baud_);
    parser_.Reset();
    RCLCPP_INFO(get_logger(), "Opened serial port %s at %d baud", port_.c_str(), baud_);
  } catch (const std::runtime_error & e) {
    RCLCPP_ERROR(get_logger(), "Failed to open serial port: %s", e.what());
  }
}

void CrsfTeleopNode::SerialTimerCallback()
{
  if (!serial_.IsOpen()) {
    if (std::chrono::steady_clock::now() - *last_open_attempt_ >= kSerialReopenPeriod) {
      TryOpenSerial();
    }
    return;
  }

  std::array<uint8_t, 512> buffer;
  try {
    std::size_t n;
    do {
      n = serial_.Read(buffer.data(), buffer.size());
      parser_.Parse(buffer.data(), n);
    } while (n == buffer.size());
  } catch (const std::runtime_error & e) {
    RCLCPP_ERROR(get_logger(), "%s, reopening %s", e.what(), port_.c_str());
    serial_.Close();
    HandleConnectionLost();
  }

  if (latest_channels_) {
    HandleRcChannels(*latest_channels_);
    latest_channels_.reset();
  }
}

void CrsfTeleopNode::HandleMessage(const crsf::Message & msg)
{
  switch (static_cast<crsf::PacketType>(msg.type)) {
    case crsf::PacketType::RC_CHANNELS_PACKED:
      if (msg.payload.size() != crsf::kRcChannelsPackedLength) {
        RCLCPP_WARN(get_logger(), "Invalid RC channels payload length: %zu", msg.payload.size());
        return;
      }
      latest_channels_ = crsf::NormalizeChannels(crsf::UnpackChannels(msg.payload));
      break;

    case crsf::PacketType::LINK_STATISTICS:
      HandleLinkStatistics(msg.payload);
      break;

    case crsf::PacketType::DEVICE_PING:
      // Sent by the remote control (EdgeTX, ELRS Lua script, RobotImg widget) when it searches
      // for devices
      RCLCPP_DEBUG(
        get_logger(), "Device ping (Destination: %s, Source: %s)", ToHex(msg.destination).c_str(),
        ToHex(msg.source).c_str());
      HandleDevicePing(msg);
      break;

    default:
      RCLCPP_WARN(
        get_logger(), "Unknown CRSF message (Type: %s, Length: %zu)", ToHex(msg.type).c_str(),
        msg.payload.size());
      break;
  }
}

void CrsfTeleopNode::HandleDevicePing(const crsf::Message & ping)
{
  // Answering is a write to the receiver, like the telemetry it is disabled with send_telemetry
  if (!send_telemetry_) {
    return;
  }
  if (
    ping.destination != crsf::kAddressBroadcast &&
    ping.destination != crsf::kAddressFlightController) {
    return;
  }

  // The robot answers as the flight controller, the device a receiver normally talks to
  crsf::Message info;
  info.type = static_cast<uint8_t>(crsf::PacketType::DEVICE_INFO);
  info.destination = ping.source;
  info.source = crsf::kAddressFlightController;
  info.payload = crsf::BuildDeviceInfoPayload(robot_name_);
  SendFrame(info);
}

void CrsfTeleopNode::HandleRcChannels(const Channels & channels)
{
  HandleChannelServicesAndMessages(channels);

  // Handle emergency stop from RC controller
  // Asserted e-stop is retransmitted once per second by republish timer
  // if enabled by the 'e_stop_republish' parameter
  // Deasserted e-stop is transmitted only once
  const bool requested_e_stop = channels[e_stop_channel_idx_] < kRequestedEStopThreshold;
  if (requested_e_stop != rc_e_stop_state_) {
    rc_e_stop_state_ = requested_e_stop;
    CallService<std_srvs::srv::Trigger>(
      rc_e_stop_state_ ? e_stop_trigger_client_ : e_stop_reset_client_);
  }

  // Disable sending cmd_vel if override switch is asserted
  const bool send_cmd_vel = !enable_cmd_vel_silence_switch_ ||
                            channels[cmd_vel_silence_channel_idx_] < kSendCmdVelThreshold;
  if (!send_cmd_vel) {
    return;
  }

  const auto speed_preset = static_cast<std::size_t>(std::clamp<long>(
    std::lround(channels[speed_preset_channel_idx_]) + 1, 0, kSpeedPresetsCount - 1));

  geometry_msgs::msg::Twist twist;
  twist.linear.x = channels[linear_velocity_channel_idx_] * linear_speed_presets_[speed_preset];
  twist.angular.z = -channels[angular_velocity_channel_idx_] * angular_speed_presets_[speed_preset];

  if (std::abs(twist.linear.x) < kPadDeadzone) {
    twist.linear.x = 0.0;
  }
  if (std::abs(twist.angular.z) < kPadDeadzone) {
    twist.angular.z = 0.0;
  }

  PublishTwist(twist);
}

void CrsfTeleopNode::HandleChannelServicesAndMessages(const Channels & channels)
{
  for (auto & ch : setbool_channels_) {
    const bool state = channels[ch.idx] > kSrvMsgThreshold;
    if (ch.state != state) {
      ch.state = state;
      auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
      request->data = state;
      CallService<std_srvs::srv::SetBool>(ch.client, request);
    }
  }

  // Trigger and Empty services are called on the rising edge of the switch
  for (auto & ch : trigger_channels_) {
    const bool state = channels[ch.idx] > kSrvMsgThreshold;
    if (ch.state != state) {
      ch.state = state;
      if (state) {
        CallService<std_srvs::srv::Trigger>(ch.client);
      }
    }
  }

  for (auto & ch : empty_channels_) {
    const bool state = channels[ch.idx] > kSrvMsgThreshold;
    if (ch.state != state) {
      ch.state = state;
      if (state) {
        CallService<std_srvs::srv::Empty>(ch.client);
      }
    }
  }

  for (const auto & ch : float_channels_) {
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(channels[ch.idx]);
    ch.publisher->publish(msg);
  }

  for (const auto & ch : bool_channels_) {
    std_msgs::msg::Bool msg;
    msg.data = channels[ch.idx] > kSrvMsgThreshold;
    ch.publisher->publish(msg);
  }
}

void CrsfTeleopNode::HandleLinkStatistics(const std::vector<uint8_t> & payload)
{
  if (payload.size() < crsf::kLinkStatisticsLength) {
    RCLCPP_WARN(get_logger(), "Invalid link statistics payload length: %zu", payload.size());
    return;
  }

  const uint8_t last_lq = link_status_.lq;

  link_status_.header.stamp = now();
  link_status_.rssi_1 = -static_cast<int16_t>(payload[0]);
  link_status_.rssi_2 = -static_cast<int16_t>(payload[1]);
  link_status_.lq = payload[2];
  link_status_.uplink_snr = static_cast<int8_t>(payload[3]);
  link_status_.used_antenna = payload[4];
  link_status_.mode = payload[5];
  link_status_.tx_power = payload[6];
  link_status_.downlink_rssi = -static_cast<int16_t>(payload[7]);
  link_status_.downlink_lq = payload[8];
  link_status_.downlink_snr = static_cast<int8_t>(payload[9]);

  const uint8_t lq = link_status_.lq;

  // Detect connection status
  if (last_lq != 0 && lq == 0) {
    RCLCPP_ERROR(get_logger(), "Connection lost");
    // Publish empty cmd_vel to stop the robot, and drop channels received before the link
    // was lost so they do not override it
    latest_channels_.reset();
    PublishTwist(geometry_msgs::msg::Twist());
  }

  if (last_lq == 0 && lq > 0) {
    RCLCPP_INFO(get_logger(), "Connected");
  }

  // Warn on low link quality
  if (last_lq != lq) {
    if (lq < kLinkQualityVeryLowThreshold) {
      RCLCPP_WARN(get_logger(), "Very low link quality: %u%%", lq);
    } else if (lq < kLinkQualityLowThreshold) {
      RCLCPP_WARN(get_logger(), "Low link quality: %u%%", lq);
    } else if (last_lq < kLinkQualityLowThreshold) {
      RCLCPP_INFO(get_logger(), "Link quality restored: %u%%", lq);
    }
  }

  link_status_pub_->publish(link_status_);
}

void CrsfTeleopNode::HandleConnectionLost()
{
  // Receiver is gone, treat it like a lost radio link
  if (link_status_.lq != 0) {
    link_status_.lq = 0;
    link_status_.downlink_lq = 0;
    link_status_.header.stamp = now();
    link_status_pub_->publish(link_status_);

    RCLCPP_ERROR(get_logger(), "Connection lost");
    PublishTwist(geometry_msgs::msg::Twist());
  }
  latest_channels_.reset();
}

void CrsfTeleopNode::EStopRepublishTimerCallback()
{
  if (rc_e_stop_state_) {
    CallService<std_srvs::srv::Trigger>(e_stop_trigger_client_);
  }
}

void CrsfTeleopNode::PublishTwist(const geometry_msgs::msg::Twist & twist)
{
  if (cmd_vel_stamped_) {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = now();
    msg.twist = twist;
    cmd_vel_stamped_pub_->publish(msg);
  } else {
    cmd_vel_pub_->publish(twist);
  }
}

void CrsfTeleopNode::BatteryStateCallback(const sensor_msgs::msg::BatteryState::SharedPtr msg)
{
  battery_state_ = msg;
  battery_state_time_ = std::chrono::steady_clock::now();
}

void CrsfTeleopNode::EStopStateCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  const bool changed = robot_e_stop_state_ != msg->data;
  robot_e_stop_state_ = msg->data;
  // Show a change right away instead of waiting for the telemetry timer
  if (changed) {
    SendEStopTelemetry();
  }
}

void CrsfTeleopNode::TelemetryTimerCallback()
{
  SendBatteryTelemetry();
  SendEStopTelemetry();
}

void CrsfTeleopNode::SendEStopTelemetry()
{
  // No timeout, the state is published only when it changes
  if (!robot_e_stop_state_) {
    return;
  }

  crsf::Message msg;
  msg.type = static_cast<uint8_t>(crsf::PacketType::FLIGHT_MODE);
  msg.payload = crsf::BuildFlightModePayload(*robot_e_stop_state_ ? kEStopMode : kReadyMode);
  SendFrame(msg);
}

void CrsfTeleopNode::SendBatteryTelemetry()
{
  if (
    !battery_state_ ||
    std::chrono::steady_clock::now() - battery_state_time_ > kBatteryStateTimeout) {
    return;
  }

  const auto & battery = *battery_state_;
  // Used capacity is only known if the battery reports both its capacity and charge
  double capacity_used_mah = 0.0;
  if (std::isfinite(battery.capacity) && std::isfinite(battery.charge)) {
    capacity_used_mah = (battery.capacity - battery.charge) * 1000.0;
  }

  crsf::Message msg;
  msg.type = static_cast<uint8_t>(crsf::PacketType::BATTERY_SENSOR);
  // BatteryState current is negative while discharging, CRSF current is unsigned
  msg.payload = crsf::BuildBatterySensorPayload(
    battery.voltage, std::abs(battery.current), capacity_used_mah, battery.percentage * 100.0);
  SendFrame(msg);
}

void CrsfTeleopNode::SendFrame(const crsf::Message & msg)
{
  if (!serial_.IsOpen()) {
    return;
  }

  const auto frame = crsf::Encode(msg);
  try {
    if (serial_.Write(frame.data(), frame.size()) != frame.size()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Serial output buffer full, telemetry frame dropped");
    }
  } catch (const std::runtime_error & e) {
    // A failed port is detected and reopened by the serial timer
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
  }
}

template <typename ServiceT>
void CrsfTeleopNode::CallService(
  const typename rclcpp::Client<ServiceT>::SharedPtr & client,
  typename ServiceT::Request::SharedPtr request)
{
  if (!client->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Service %s is not available", client->get_service_name());
    return;
  }

  // Drop requests that never got a response so they do not accumulate
  client->prune_requests_older_than(std::chrono::system_clock::now() - kServiceRequestTimeout);

  client->async_send_request(
    request, [logger = get_logger(), name = std::string(client->get_service_name())](
               typename rclcpp::Client<ServiceT>::SharedFuture future) {
      if constexpr (!std::is_same_v<ServiceT, std_srvs::srv::Empty>) {
        const auto response = future.get();
        if (!response->success) {
          RCLCPP_WARN(logger, "Service %s failed: %s", name.c_str(), response->message.c_str());
        }
      }
    });
}

}  // namespace husarion_ugv_crsf_teleop

RCLCPP_COMPONENTS_REGISTER_NODE(husarion_ugv_crsf_teleop::CrsfTeleopNode)
