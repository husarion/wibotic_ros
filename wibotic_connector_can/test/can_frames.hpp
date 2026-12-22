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

#ifndef WIBOTIC_CONNECTOR_CAN_TEST_CAN_FRAMES_HPP_
#define WIBOTIC_CONNECTOR_CAN_TEST_CAN_FRAMES_HPP_

#include <string>
#include <vector>

#include "wibotic_connector_can/uavcan_codec.hpp"

namespace wibotic_connector_can::test
{

// candump -L style "ID#DATA".
inline CanFrame Frame(const std::string & text)
{
  const auto hash = text.find('#');
  CanFrame frame;
  frame.id = static_cast<std::uint32_t>(std::stoul(text.substr(0, hash), nullptr, 16));
  const std::string data = text.substr(hash + 1);
  frame.len = static_cast<std::uint8_t>(data.size() / 2);
  for (std::size_t i = 0; i < frame.len; ++i) {
    frame.data[i] = static_cast<std::uint8_t>(std::stoul(data.substr(2 * i, 2), nullptr, 16));
  }
  return frame;
}

inline std::vector<CanFrame> Frames(const std::vector<std::string> & texts)
{
  std::vector<CanFrame> frames;
  for (const auto & text : texts) {
    frames.push_back(Frame(text));
  }
  return frames;
}

// Captured on a Lynx WCH01 receiver (node 18), 2026-12-22.
inline const std::vector<std::string> kDroneCanInfoOffDock{
  "104EE812#54B97B500000539C", "104EE812#350D2B974E00003C", "104EE812#0000000000005C"};
inline const std::vector<std::string> kCyphalInfoOffDock{
  "106FD212#40710F42000000A0", "106FD212#003A54AA3EFE9400", "106FD212#613D000000000020",
  "106FD212#000000F0E3D24100", "106FD212#001B0960"};
inline const std::vector<std::string> kCyphalInfoCharging{
  "106FD212#4B0C19426722A1A7", "106FD212#408F3010429D8307", "106FD212#1A420000A040C327",
  "106FD212#09BB40C022454207", "106FD212#02627267"};
// libuavcan node 20 writing ChargerEnable, and the receiver's replies.
inline const std::vector<std::string> kGetSetDisableRequestTid0{
  "180B9294#040B1C0100000080", "180B9294#000000000060"};
inline const std::vector<std::string> kGetSetEnableRequestTid1{
  "180B9294#D74C1C0101000081", "180B9294#000000000061"};
inline const std::vector<std::string> kGetSetDisableResponseTid0{
  "180B1492#4A5D690000000080", "180B1492#0000000048000020", "180B1492#454E424C40"};
inline const std::vector<std::string> kGetSetEnableResponseTid1{
  "180B1492#BCD0790100000081", "180B1492#0000000048000021", "180B1492#454E424C41"};

}  // namespace wibotic_connector_can::test

#endif  // WIBOTIC_CONNECTOR_CAN_TEST_CAN_FRAMES_HPP_
