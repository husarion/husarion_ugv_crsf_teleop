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

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <vector>

#include "husarion_ugv_crsf_teleop/crsf_teleop_node.hpp"

using husarion_ugv_crsf_teleop::CrsfTeleopNode;

class TestCrsfTeleopNode : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  static std::shared_ptr<CrsfTeleopNode> CreateNode(std::vector<rclcpp::Parameter> parameters)
  {
    // A port that does not exist, so the test never opens a real receiver
    parameters.emplace_back("port", "/dev/crsf_teleop_test_nonexistent");
    return std::make_shared<CrsfTeleopNode>(rclcpp::NodeOptions().parameter_overrides(parameters));
  }
};

TEST_F(TestCrsfTeleopNode, NoAuxChannelsByDefault)
{
  std::shared_ptr<CrsfTeleopNode> node;
  ASSERT_NO_THROW(node = CreateNode({}));
  EXPECT_EQ(node->get_parameter("aux_channels.ch9").as_string(), "");
}

TEST_F(TestCrsfTeleopNode, AcceptsAllAuxChannelInterfaces)
{
  EXPECT_NO_THROW(CreateNode({
    {"aux_channels.ch9", "set_bool"},
    {"aux_channels.ch10", "trigger"},
    {"aux_channels.ch12", "empty"},
    {"aux_channels.ch13", "float"},
    {"aux_channels.ch14", "bool"},
  }));
}

TEST_F(TestCrsfTeleopNode, RejectsUnknownAuxChannelInterface)
{
  EXPECT_THROW(CreateNode({{"aux_channels.ch9", "setbool"}}), std::invalid_argument);
}

TEST_F(TestCrsfTeleopNode, RejectsAuxChannelUsedByControl)
{
  // Channel 5 is the default e-stop channel
  EXPECT_THROW(CreateNode({{"aux_channels.ch5", "bool"}}), std::invalid_argument);
}

TEST_F(TestCrsfTeleopNode, SilenceChannelIsFreeOnlyWhenSwitchDisabled)
{
  EXPECT_NO_THROW(CreateNode({
    {"enable_cmd_vel_silence_switch", false},
    {"aux_channels.ch7", "bool"},
  }));
  EXPECT_THROW(
    CreateNode({
      {"enable_cmd_vel_silence_switch", true},
      {"aux_channels.ch7", "bool"},
    }),
    std::invalid_argument);
}
