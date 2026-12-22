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

#ifndef HUSARION_UGV_CRSF_TELEOP_SERIAL_PORT_HPP_
#define HUSARION_UGV_CRSF_TELEOP_SERIAL_PORT_HPP_

#include <cstddef>
#include <cstdint>
#include <string>

namespace husarion_ugv_crsf_teleop
{

// Minimal non-blocking raw (8N1) serial port
class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();

  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  // Throws std::runtime_error on failure
  void Open(const std::string & port, int baud);
  void Close();
  bool IsOpen() const { return fd_ >= 0; }

  // Reads available bytes without blocking. Returns the number of bytes read (0 if no data).
  // Throws std::runtime_error if the port fails, e.g. the device was unplugged.
  std::size_t Read(uint8_t * buffer, std::size_t size);

  // Writes without blocking. Returns the number of bytes written, which is less than size if
  // the output buffer is full. Throws std::runtime_error if the port fails.
  std::size_t Write(const uint8_t * data, std::size_t size);

  static bool IsBaudSupported(int baud);

private:
  int fd_ = -1;
};

}  // namespace husarion_ugv_crsf_teleop

#endif  // HUSARION_UGV_CRSF_TELEOP_SERIAL_PORT_HPP_
