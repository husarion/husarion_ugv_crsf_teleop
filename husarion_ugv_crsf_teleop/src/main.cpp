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

#include <cstdio>
#include <exception>
#include <filesystem>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

#include "husarion_ugv_crsf_teleop/crsf_teleop_node.hpp"
#include "husarion_ugv_crsf_teleop/params_file.hpp"

int main(int argc, char ** argv)
{
  using husarion_ugv_crsf_teleop::SanitizeParamsFileArguments;

  // Allow `key: []` in parameters files, which rclcpp cannot load on its own
  const auto sanitized = SanitizeParamsFileArguments(argc, argv);
  std::vector<const char *> args;
  for (const auto & arg : sanitized.args) {
    args.push_back(arg.c_str());
  }

  rclcpp::init(static_cast<int>(args.size()), args.data());

  // Parameters files are parsed during rclcpp::init()
  for (const auto & file : sanitized.temp_files) {
    std::error_code ec;
    std::filesystem::remove(file, ec);
  }

  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<husarion_ugv_crsf_teleop::CrsfTeleopNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("crsf_teleop"), "%s", e.what());
    exit_code = 1;
  }

  rclcpp::shutdown();
  return exit_code;
}
