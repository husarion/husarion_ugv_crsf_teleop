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

#include "husarion_ugv_crsf_teleop/params_file.hpp"

#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace husarion_ugv_crsf_teleop
{
namespace
{

std::string WriteTempFile(const std::string & content)
{
  std::string path =
    (std::filesystem::temp_directory_path() / "crsf_teleop_params_XXXXXX").string();
  const int fd = ::mkstemp(path.data());
  if (fd < 0) {
    throw std::runtime_error("Failed to create a temporary parameters file");
  }
  ::close(fd);

  std::ofstream file(path);
  file << content;
  if (!file) {
    std::filesystem::remove(path);
    throw std::runtime_error("Failed to write temporary parameters file " + path);
  }
  return path;
}

}  // namespace

std::string RemoveEmptyLists(const std::string & yaml)
{
  // A mapping entry whose value is an empty flow sequence, optionally followed by a comment
  static const std::regex kEmptyListEntry(R"(^[ \t]*[^#\s][^#]*:[ \t]*\[[ \t]*\][ \t]*(#.*)?\r?$)");

  std::istringstream input(yaml);
  std::string result;
  std::string line;
  while (std::getline(input, line)) {
    if (!std::regex_match(line, kEmptyListEntry)) {
      result += line + "\n";
    }
  }
  return result;
}

SanitizedArguments SanitizeParamsFileArguments(int argc, const char * const * argv)
{
  SanitizedArguments result;
  bool in_ros_args = false;

  for (int i = 0; i < argc; ++i) {
    const std::string arg = argv[i];
    result.args.push_back(arg);

    if (arg == "--ros-args") {
      in_ros_args = true;
    } else if (arg == "--") {
      in_ros_args = false;
    } else if (in_ros_args && arg == "--params-file" && i + 1 < argc) {
      const std::string path = argv[++i];
      std::ifstream file(path);
      std::stringstream content;
      content << file.rdbuf();

      // Leave unreadable files to rcl, which reports a proper error
      const auto sanitized = file ? RemoveEmptyLists(content.str()) : std::string();
      if (!file || sanitized == content.str()) {
        result.args.push_back(path);
        continue;
      }

      result.temp_files.push_back(WriteTempFile(sanitized));
      result.args.push_back(result.temp_files.back());
    }
  }
  return result;
}

}  // namespace husarion_ugv_crsf_teleop
