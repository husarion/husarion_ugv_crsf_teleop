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

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "husarion_ugv_crsf_teleop/params_file.hpp"

using husarion_ugv_crsf_teleop::RemoveEmptyLists;
using husarion_ugv_crsf_teleop::SanitizeParamsFileArguments;

namespace
{

constexpr char kParams[] =
  "/**:\n"
  "  crsf_teleop:\n"
  "    ros__parameters:\n"
  "      port: /dev/ttyUSBPAD\n"
  "      linear_speed_presets: [0.4, 1.2, 2.0]\n"
  "      channels_srv_setbool: []\n"
  "      channels_srv_trigger: [ ]  # unused\n"
  "      channels_msg_bool: [16]\n"
  "      # channels_msg_float: []\n";

constexpr char kSanitizedParams[] =
  "/**:\n"
  "  crsf_teleop:\n"
  "    ros__parameters:\n"
  "      port: /dev/ttyUSBPAD\n"
  "      linear_speed_presets: [0.4, 1.2, 2.0]\n"
  "      channels_msg_bool: [16]\n"
  "      # channels_msg_float: []\n";

std::string ReadFile(const std::string & path)
{
  std::ifstream file(path);
  std::stringstream content;
  content << file.rdbuf();
  return content.str();
}

class SanitizeArgumentsTest : public testing::Test
{
protected:
  void SetUp() override
  {
    path_ = (std::filesystem::temp_directory_path() / "test_params_file.yaml").string();
  }

  void TearDown() override { std::filesystem::remove(path_); }

  void WriteParams(const std::string & content) { std::ofstream(path_) << content; }

  std::string path_;
};

}  // namespace

TEST(RemoveEmptyLists, RemovesOnlyEmptyListEntries)
{
  EXPECT_EQ(RemoveEmptyLists(kParams), kSanitizedParams);
}

TEST(RemoveEmptyLists, KeepsFileWithoutEmptyLists)
{
  EXPECT_EQ(RemoveEmptyLists(kSanitizedParams), kSanitizedParams);
}

TEST_F(SanitizeArgumentsTest, ReplacesParamsFileWithEmptyLists)
{
  WriteParams(kParams);
  const char * argv[] = {"node",           "--ros-args",    "-r",
                         "__ns:=/panther", "--params-file", path_.c_str()};

  const auto result = SanitizeParamsFileArguments(6, argv);

  ASSERT_EQ(result.temp_files.size(), 1u);
  const std::vector<std::string> expected{"node",           "--ros-args",    "-r",
                                          "__ns:=/panther", "--params-file", result.temp_files[0]};
  EXPECT_EQ(result.args, expected);
  EXPECT_EQ(ReadFile(result.temp_files[0]), kSanitizedParams);

  std::filesystem::remove(result.temp_files[0]);
}

TEST_F(SanitizeArgumentsTest, KeepsParamsFileWithoutEmptyLists)
{
  WriteParams(kSanitizedParams);
  const char * argv[] = {"node", "--ros-args", "--params-file", path_.c_str()};

  const auto result = SanitizeParamsFileArguments(4, argv);

  EXPECT_TRUE(result.temp_files.empty());
  EXPECT_EQ(result.args.back(), path_);
}

TEST_F(SanitizeArgumentsTest, IgnoresArgumentsOutsideRosArgs)
{
  WriteParams(kParams);
  const char * argv[] = {"node", "--params-file", path_.c_str(), "--ros-args",
                         "--",   "--params-file", path_.c_str()};

  const auto result = SanitizeParamsFileArguments(7, argv);

  EXPECT_TRUE(result.temp_files.empty());
  EXPECT_EQ(result.args.size(), 7u);
}

TEST(SanitizeArguments, KeepsMissingParamsFile)
{
  const char * argv[] = {"node", "--ros-args", "--params-file", "/nonexistent/params.yaml"};

  const auto result = SanitizeParamsFileArguments(4, argv);

  EXPECT_TRUE(result.temp_files.empty());
  EXPECT_EQ(result.args.back(), "/nonexistent/params.yaml");
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
