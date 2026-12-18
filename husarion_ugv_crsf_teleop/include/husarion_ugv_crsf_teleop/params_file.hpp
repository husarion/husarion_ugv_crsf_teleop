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

#ifndef HUSARION_UGV_CRSF_TELEOP_PARAMS_FILE_HPP_
#define HUSARION_UGV_CRSF_TELEOP_PARAMS_FILE_HPP_

#include <string>
#include <vector>

// rcl parses `key: []` from a parameters file into a parameter without a value, and rclcpp
// aborts node creation on it ("No parameter value set"). These helpers drop such entries
// from parameters files before they reach rclcpp, so the parameters keep their declared
// (empty list) defaults.
namespace husarion_ugv_crsf_teleop
{

// Returns the YAML text without lines of the form `key: []`
std::string RemoveEmptyLists(const std::string & yaml);

struct SanitizedArguments
{
  std::vector<std::string> args;
  std::vector<std::string> temp_files;  // to be removed once rclcpp::init() has read them
};

// Replaces every `--params-file FILE` (within --ros-args) whose file contains empty lists
// with a temporary copy that has them removed. Other arguments are kept unchanged.
SanitizedArguments SanitizeParamsFileArguments(int argc, const char * const * argv);

}  // namespace husarion_ugv_crsf_teleop

#endif  // HUSARION_UGV_CRSF_TELEOP_PARAMS_FILE_HPP_
