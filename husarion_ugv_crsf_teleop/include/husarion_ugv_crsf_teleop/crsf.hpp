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

#ifndef HUSARION_UGV_CRSF_TELEOP_CRSF_HPP_
#define HUSARION_UGV_CRSF_TELEOP_CRSF_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string_view>
#include <vector>

// CRSF protocol, see https://github.com/crsf-wg/crsf/wiki
namespace husarion_ugv_crsf_teleop::crsf
{

constexpr uint8_t kSync = 0xC8;
constexpr uint8_t kSyncEdgeTx = 0xEE;

// Frame: [sync][length][type][payload...][crc], length counts type + payload + crc
constexpr std::size_t kMaxFrameSize = 64;
constexpr uint8_t kMinFrameLength = 2;
constexpr uint8_t kMaxFrameLength = kMaxFrameSize - 2;

// Frame types from 0x28 up use the extended format: [type][destination][source][payload...]
constexpr uint8_t kExtendedTypeStart = 0x28;

constexpr std::size_t kRcChannelsPackedLength = 22;
constexpr std::size_t kRcChannelsCount = 16;
constexpr std::size_t kLinkStatisticsLength = 10;
constexpr std::size_t kBatterySensorLength = 8;
constexpr std::size_t kMaxFlightModeLength = 15;  // characters, without the terminating null
constexpr std::size_t kMaxDeviceNameLength = 31;  // characters, without the terminating null

// Device addresses used in extended frames
constexpr uint8_t kAddressBroadcast = 0x00;
constexpr uint8_t kAddressFlightController = 0xC8;

enum class PacketType : uint8_t {
  GPS = 0x02,
  VARIO = 0x07,
  BATTERY_SENSOR = 0x08,
  BARO_ALTITUDE = 0x09,
  HEARTBEAT = 0x0B,
  VIDEO_TRANSMITTER = 0x0F,
  LINK_STATISTICS = 0x14,
  RC_CHANNELS_PACKED = 0x16,
  RC_CHANNELS_SUBSET = 0x17,
  LINK_RX_ID = 0x1C,
  LINK_TX_ID = 0x1D,
  ATTITUDE = 0x1E,
  FLIGHT_MODE = 0x21,
  DEVICE_PING = 0x28,
  DEVICE_INFO = 0x29,
  PARAM_ENTRY = 0x2B,
  PARAM_READ = 0x2C,
  PARAM_WRITE = 0x2D,
  ELRS_STATUS = 0x2E,
  COMMAND = 0x32,
  RADIO_ID = 0x3A,
  KISS_REQUEST = 0x78,
  KISS_RESPONSE = 0x79,
  MSP_REQUEST = 0x7A,
  MSP_RESPONSE = 0x7B,
  MSP_WRITE = 0x7C,
  DISPLAYPORT_CMD = 0x7D,
  CUSTOM_TELEMETRY = 0x80,
};

struct Message
{
  uint8_t type = 0;
  uint8_t destination = 0;  // extended frames only
  uint8_t source = 0;       // extended frames only
  std::vector<uint8_t> payload;

  bool IsExtended() const { return IsExtendedType(type); }
  static bool IsExtendedType(uint8_t type) { return type >= kExtendedTypeStart; }
};

uint8_t Crc8DvbS2(uint8_t crc, uint8_t byte);
uint8_t Crc8DvbS2(const uint8_t * data, std::size_t size);

// Serializes a message into a complete frame
std::vector<uint8_t> Encode(const Message & msg, uint8_t sync = kSync);

// Builds a BATTERY_SENSOR payload, shown by EdgeTX as the RxBt, Curr, Capa and Bat% sensors.
// Values are clamped to the field ranges, NaN is sent as 0.
std::vector<uint8_t> BuildBatterySensorPayload(
  double voltage, double current, double capacity_used_mah, double remaining_percent);

// Builds a FLIGHT_MODE payload, shown by EdgeTX as the FM sensor. The text is null-terminated
// and truncated to kMaxFlightModeLength characters.
std::vector<uint8_t> BuildFlightModePayload(std::string_view mode);

// Builds a DEVICE_INFO payload (without the destination and source of the extended frame) for a
// device without parameters: [name][0][serial][hardware id][firmware id][parameter count]
// [parameter version]. The name is truncated to kMaxDeviceNameLength characters.
std::vector<uint8_t> BuildDeviceInfoPayload(std::string_view name);

// Splits a byte stream into CRSF frames. Bytes that do not form a valid frame are skipped.
class Parser
{
public:
  using MessageCallback = std::function<void(const Message &)>;

  explicit Parser(MessageCallback on_message) : on_message_(std::move(on_message)) {}

  void Parse(const uint8_t * data, std::size_t size);
  void Reset() { buffer_.clear(); }

private:
  MessageCallback on_message_;
  std::vector<uint8_t> buffer_;
};

// Unpacks a RC_CHANNELS_PACKED payload into 16 raw 11-bit channel values
std::array<uint16_t, kRcChannelsCount> UnpackChannels(const std::vector<uint8_t> & payload);

// Maps raw channel values from the CRSF range [172, 1812] to [-1, 1]
std::array<double, kRcChannelsCount> NormalizeChannels(
  const std::array<uint16_t, kRcChannelsCount> & channels);

}  // namespace husarion_ugv_crsf_teleop::crsf

#endif  // HUSARION_UGV_CRSF_TELEOP_CRSF_HPP_
