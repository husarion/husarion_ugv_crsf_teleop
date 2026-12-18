// Copyright 2026 Husarion sp. z o.o.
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

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "husarion_ugv_crsf_teleop/crsf.hpp"

namespace crsf = husarion_ugv_crsf_teleop::crsf;

namespace
{

std::vector<uint8_t> PackChannels(const std::array<uint16_t, crsf::kRcChannelsCount> & channels)
{
  std::vector<uint8_t> packed(crsf::kRcChannelsPackedLength, 0);
  std::size_t bit = 0;
  for (const auto channel : channels) {
    for (int i = 0; i < 11; ++i, ++bit) {
      if (channel & (1 << i)) {
        packed[bit / 8] |= static_cast<uint8_t>(1 << (bit % 8));
      }
    }
  }
  return packed;
}

crsf::Message MakeRcChannelsMessage()
{
  std::array<uint16_t, crsf::kRcChannelsCount> channels;
  for (std::size_t i = 0; i < channels.size(); ++i) {
    channels[i] = static_cast<uint16_t>(172 + i * 100);
  }
  crsf::Message msg;
  msg.type = static_cast<uint8_t>(crsf::PacketType::RC_CHANNELS_PACKED);
  msg.payload = PackChannels(channels);
  return msg;
}

class ParserTest : public testing::Test
{
protected:
  void Feed(const std::vector<uint8_t> & data) { parser_.Parse(data.data(), data.size()); }

  std::vector<crsf::Message> messages_;
  crsf::Parser parser_{[this](const crsf::Message & msg) { messages_.push_back(msg); }};
};

}  // namespace

TEST(Crc8DvbS2, MatchesCheckValue)
{
  const std::string data = "123456789";
  EXPECT_EQ(crsf::Crc8DvbS2(reinterpret_cast<const uint8_t *>(data.data()), data.size()), 0xBC);
}

TEST(UnpackChannels, RoundTrip)
{
  std::array<uint16_t, crsf::kRcChannelsCount> channels{};
  for (std::size_t i = 0; i < channels.size(); ++i) {
    channels[i] = static_cast<uint16_t>((i * 137 + 5) & 0x7FF);
  }
  channels[0] = 0x7FF;
  channels[15] = 0;

  EXPECT_EQ(crsf::UnpackChannels(PackChannels(channels)), channels);
}

TEST(UnpackChannels, RejectsInvalidLength)
{
  EXPECT_THROW(crsf::UnpackChannels(std::vector<uint8_t>(21)), std::invalid_argument);
}

TEST(NormalizeChannels, MapsCrsfRange)
{
  std::array<uint16_t, crsf::kRcChannelsCount> channels{};
  channels.fill(992);
  channels[0] = 172;
  channels[1] = 1812;

  const auto normalized = crsf::NormalizeChannels(channels);
  EXPECT_DOUBLE_EQ(normalized[0], -1.0);
  EXPECT_DOUBLE_EQ(normalized[1], 1.0);
  EXPECT_DOUBLE_EQ(normalized[2], 0.0);
}

TEST_F(ParserTest, ParsesFrame)
{
  const auto msg = MakeRcChannelsMessage();
  Feed(crsf::Encode(msg));

  ASSERT_EQ(messages_.size(), 1u);
  EXPECT_EQ(messages_[0].type, msg.type);
  EXPECT_EQ(messages_[0].payload, msg.payload);
}

TEST_F(ParserTest, ParsesEdgeTxSync)
{
  Feed(crsf::Encode(MakeRcChannelsMessage(), crsf::kSyncEdgeTx));
  EXPECT_EQ(messages_.size(), 1u);
}

TEST_F(ParserTest, ParsesFrameSplitIntoChunks)
{
  const auto frame = crsf::Encode(MakeRcChannelsMessage());
  for (const auto byte : frame) {
    Feed({byte});
  }
  EXPECT_EQ(messages_.size(), 1u);
}

TEST_F(ParserTest, ParsesConsecutiveFrames)
{
  crsf::Message link;
  link.type = static_cast<uint8_t>(crsf::PacketType::LINK_STATISTICS);
  link.payload = {10, 20, 100, 0xF6, 1, 2, 3, 30, 99, 5};

  auto data = crsf::Encode(MakeRcChannelsMessage());
  const auto link_frame = crsf::Encode(link);
  data.insert(data.end(), link_frame.begin(), link_frame.end());
  Feed(data);

  ASSERT_EQ(messages_.size(), 2u);
  EXPECT_EQ(messages_[1].type, link.type);
  EXPECT_EQ(messages_[1].payload, link.payload);
}

TEST_F(ParserTest, SkipsGarbageAndCorruptedFrames)
{
  auto corrupted = crsf::Encode(MakeRcChannelsMessage());
  corrupted[5] ^= 0x01;

  std::vector<uint8_t> data{0x00, 0xC8, 0x00, 0xC8, 0xFF, 0x12};
  data.insert(data.end(), corrupted.begin(), corrupted.end());
  const auto valid = crsf::Encode(MakeRcChannelsMessage());
  data.insert(data.end(), valid.begin(), valid.end());
  Feed(data);

  ASSERT_EQ(messages_.size(), 1u);
  EXPECT_EQ(messages_[0].payload, MakeRcChannelsMessage().payload);
}

TEST_F(ParserTest, ParsesExtendedFrame)
{
  crsf::Message msg;
  msg.type = static_cast<uint8_t>(crsf::PacketType::DEVICE_INFO);
  msg.destination = 0xEA;
  msg.source = 0xEE;
  msg.payload = {1, 2, 3};
  Feed(crsf::Encode(msg));

  ASSERT_EQ(messages_.size(), 1u);
  EXPECT_EQ(messages_[0].destination, 0xEA);
  EXPECT_EQ(messages_[0].source, 0xEE);
  EXPECT_EQ(messages_[0].payload, msg.payload);
}

TEST_F(ParserTest, ParsesEmptyPayload)
{
  crsf::Message msg;
  msg.type = static_cast<uint8_t>(crsf::PacketType::HEARTBEAT);
  Feed(crsf::Encode(msg));

  ASSERT_EQ(messages_.size(), 1u);
  EXPECT_TRUE(messages_[0].payload.empty());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
