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

#include "husarion_ugv_crsf_teleop/crsf.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace husarion_ugv_crsf_teleop::crsf
{

uint8_t Crc8DvbS2(uint8_t crc, uint8_t byte)
{
  crc ^= byte;
  for (int i = 0; i < 8; ++i) {
    crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0xD5) : static_cast<uint8_t>(crc << 1);
  }
  return crc;
}

uint8_t Crc8DvbS2(const uint8_t * data, std::size_t size)
{
  uint8_t crc = 0;
  for (std::size_t i = 0; i < size; ++i) {
    crc = Crc8DvbS2(crc, data[i]);
  }
  return crc;
}

std::vector<uint8_t> Encode(const Message & msg, uint8_t sync)
{
  std::vector<uint8_t> body{msg.type};
  if (msg.IsExtended()) {
    body.push_back(msg.destination);
    body.push_back(msg.source);
  }
  body.insert(body.end(), msg.payload.begin(), msg.payload.end());

  const std::size_t length = body.size() + 1;  // + crc
  if (length > kMaxFrameLength) {
    throw std::invalid_argument("CRSF payload too long");
  }

  std::vector<uint8_t> frame{sync, static_cast<uint8_t>(length)};
  frame.insert(frame.end(), body.begin(), body.end());
  frame.push_back(Crc8DvbS2(body.data(), body.size()));
  return frame;
}

void Parser::Parse(const uint8_t * data, std::size_t size)
{
  buffer_.insert(buffer_.end(), data, data + size);

  std::size_t pos = 0;
  while (true) {
    while (pos < buffer_.size() && buffer_[pos] != kSync && buffer_[pos] != kSyncEdgeTx) {
      ++pos;
    }

    if (buffer_.size() - pos < 2) {
      break;
    }

    const uint8_t length = buffer_[pos + 1];
    if (length < kMinFrameLength || length > kMaxFrameLength) {
      ++pos;  // not a frame start, resync from the next byte
      continue;
    }

    const std::size_t frame_size = static_cast<std::size_t>(length) + 2;
    if (buffer_.size() - pos < frame_size) {
      break;  // wait for the rest of the frame
    }

    const uint8_t * frame = &buffer_[pos];
    const uint8_t type = frame[2];
    const std::size_t header_size = Message::IsExtendedType(type) ? 5 : 3;
    const uint8_t crc = Crc8DvbS2(frame + 2, length - 1);

    if (frame_size < header_size + 1 || crc != frame[frame_size - 1]) {
      ++pos;
      continue;
    }

    Message msg;
    msg.type = type;
    if (msg.IsExtended()) {
      msg.destination = frame[3];
      msg.source = frame[4];
    }
    msg.payload.assign(frame + header_size, frame + frame_size - 1);

    pos += frame_size;

    if (on_message_) {
      on_message_(msg);
    }
  }

  buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(pos));
}

std::array<uint16_t, kRcChannelsCount> UnpackChannels(const std::vector<uint8_t> & payload)
{
  if (payload.size() != kRcChannelsPackedLength) {
    throw std::invalid_argument("RC_CHANNELS_PACKED payload must be 22 bytes long");
  }

  // Channels are packed as consecutive 11-bit little-endian values
  std::array<uint16_t, kRcChannelsCount> channels{};
  uint32_t bit_buffer = 0;
  int bits = 0;
  std::size_t byte_idx = 0;
  for (auto & channel : channels) {
    while (bits < 11) {
      bit_buffer |= static_cast<uint32_t>(payload[byte_idx++]) << bits;
      bits += 8;
    }
    channel = static_cast<uint16_t>(bit_buffer & 0x7FF);
    bit_buffer >>= 11;
    bits -= 11;
  }
  return channels;
}

std::vector<uint8_t> BuildBatterySensorPayload(
  double voltage, double current, double capacity_used_mah, double remaining_percent)
{
  const auto to_field = [](double value, double max) -> uint32_t {
    if (std::isnan(value)) {
      return 0;
    }
    return static_cast<uint32_t>(std::lround(std::clamp(value, 0.0, max)));
  };

  // All fields are unsigned big-endian: voltage in 0.1 V, current in 0.1 A (uint16),
  // used capacity in mAh (uint24) and remaining capacity in % (uint8)
  const uint32_t voltage_dv = to_field(voltage * 10.0, 0xFFFF);
  const uint32_t current_da = to_field(current * 10.0, 0xFFFF);
  const uint32_t capacity = to_field(capacity_used_mah, 0xFFFFFF);
  const uint32_t percent = to_field(remaining_percent, 100.0);

  return {
    static_cast<uint8_t>(voltage_dv >> 8), static_cast<uint8_t>(voltage_dv),
    static_cast<uint8_t>(current_da >> 8), static_cast<uint8_t>(current_da),
    static_cast<uint8_t>(capacity >> 16),  static_cast<uint8_t>(capacity >> 8),
    static_cast<uint8_t>(capacity),        static_cast<uint8_t>(percent),
  };
}

std::vector<uint8_t> BuildFlightModePayload(std::string_view mode)
{
  mode = mode.substr(0, kMaxFlightModeLength);
  std::vector<uint8_t> payload(mode.begin(), mode.end());
  payload.push_back('\0');
  return payload;
}

std::vector<uint8_t> BuildDeviceInfoPayload(std::string_view name)
{
  name = name.substr(0, kMaxDeviceNameLength);
  std::vector<uint8_t> payload(name.begin(), name.end());
  payload.push_back('\0');
  // Serial number, hardware and firmware ids (uint32 each) are not used. A serial number of
  // "ELRS" would make the ELRS Lua script treat the robot as an ELRS device, so it stays 0.
  payload.insert(payload.end(), 12, 0);
  payload.push_back(0);  // parameter count
  payload.push_back(0);  // parameter protocol version
  return payload;
}

std::array<double, kRcChannelsCount> NormalizeChannels(
  const std::array<uint16_t, kRcChannelsCount> & channels)
{
  std::array<double, kRcChannelsCount> normalized{};
  for (std::size_t i = 0; i < kRcChannelsCount; ++i) {
    normalized[i] = (static_cast<double>(channels[i]) - 992.0) / 820.0;
  }
  return normalized;
}

}  // namespace husarion_ugv_crsf_teleop::crsf
