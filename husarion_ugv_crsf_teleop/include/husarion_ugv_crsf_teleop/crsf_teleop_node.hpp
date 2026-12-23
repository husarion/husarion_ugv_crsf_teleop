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

#ifndef HUSARION_UGV_CRSF_TELEOP_CRSF_TELEOP_NODE_HPP_
#define HUSARION_UGV_CRSF_TELEOP_CRSF_TELEOP_NODE_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <husarion_ugv_crsf_interfaces/msg/link_status.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/empty.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <vector>

#include "husarion_ugv_crsf_teleop/crsf.hpp"
#include "husarion_ugv_crsf_teleop/serial_port.hpp"

namespace husarion_ugv_crsf_teleop
{

using Channels = std::array<double, crsf::kRcChannelsCount>;

class CrsfTeleopNode : public rclcpp::Node
{
public:
  explicit CrsfTeleopNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  template <typename ServiceT>
  struct ServiceChannel
  {
    std::size_t idx;  // 0-based channel index
    typename rclcpp::Client<ServiceT>::SharedPtr client;
    std::optional<bool> state;  // unknown until the first RC channels frame
  };

  template <typename MessageT>
  struct MessageChannel
  {
    std::size_t idx;  // 0-based channel index
    typename rclcpp::Publisher<MessageT>::SharedPtr publisher;
  };

  void DeclareParameters();
  std::size_t GetChannelIndexParameter(const std::string & name);
  void CheckAuxChannelIsFree(std::size_t idx, const std::string & name) const;
  void CreateAuxChannelInterfaces();

  void SerialTimerCallback();
  void TryOpenSerial();

  void HandleMessage(const crsf::Message & msg);
  void HandleRcChannels(const Channels & channels);
  void HandleChannelServicesAndMessages(const Channels & channels);
  void HandleLinkStatistics(const std::vector<uint8_t> & payload);
  void HandleDevicePing(const crsf::Message & ping);
  void HandleConnectionLost();

  void EStopRepublishTimerCallback();
  void PublishTwist(const geometry_msgs::msg::Twist & twist);

  void BatteryStateCallback(const sensor_msgs::msg::BatteryState::SharedPtr msg);
  void EStopStateCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void TelemetryTimerCallback();
  void SendBatteryTelemetry();
  void SendEStopTelemetry();
  void SendFrame(const crsf::Message & msg);

  template <typename ServiceT>
  void CallService(
    const typename rclcpp::Client<ServiceT>::SharedPtr & client,
    typename ServiceT::Request::SharedPtr request = std::make_shared<typename ServiceT::Request>());

  // Parameters
  std::string port_;
  int baud_;
  bool cmd_vel_stamped_;
  bool enable_cmd_vel_silence_switch_;
  std::vector<double> linear_speed_presets_;
  std::vector<double> angular_speed_presets_;
  std::size_t linear_velocity_channel_idx_;
  std::size_t angular_velocity_channel_idx_;
  std::size_t e_stop_channel_idx_;
  std::size_t cmd_vel_silence_channel_idx_;
  std::size_t speed_preset_channel_idx_;
  bool send_telemetry_;
  std::string robot_name_;

  // ROS interfaces
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_pub_;
  rclcpp::Publisher<husarion_ugv_crsf_interfaces::msg::LinkStatus>::SharedPtr link_status_pub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr e_stop_trigger_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr e_stop_reset_client_;

  std::vector<ServiceChannel<std_srvs::srv::SetBool>> setbool_channels_;
  std::vector<ServiceChannel<std_srvs::srv::Trigger>> trigger_channels_;
  std::vector<ServiceChannel<std_srvs::srv::Empty>> empty_channels_;
  std::vector<MessageChannel<std_msgs::msg::Float32>> float_channels_;
  std::vector<MessageChannel<std_msgs::msg::Bool>> bool_channels_;

  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr e_stop_sub_;

  rclcpp::TimerBase::SharedPtr serial_timer_;
  rclcpp::TimerBase::SharedPtr e_stop_republish_timer_;
  rclcpp::TimerBase::SharedPtr telemetry_timer_;

  // State
  SerialPort serial_;
  crsf::Parser parser_;
  std::optional<std::chrono::steady_clock::time_point> last_open_attempt_;
  std::optional<Channels> latest_channels_;  // newest RC frame not handled yet
  husarion_ugv_crsf_interfaces::msg::LinkStatus link_status_;
  bool rc_e_stop_state_ = true;
  sensor_msgs::msg::BatteryState::SharedPtr battery_state_;  // newest, for telemetry
  std::chrono::steady_clock::time_point battery_state_time_;
  std::optional<bool> robot_e_stop_state_;  // unknown until the first message
};

}  // namespace husarion_ugv_crsf_teleop

#endif  // HUSARION_UGV_CRSF_TELEOP_CRSF_TELEOP_NODE_HPP_
