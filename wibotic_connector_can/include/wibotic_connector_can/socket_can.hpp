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

#ifndef WIBOTIC_CONNECTOR_CAN_SOCKET_CAN_HPP_
#define WIBOTIC_CONNECTOR_CAN_SOCKET_CAN_HPP_

#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include "wibotic_connector_can/uavcan_codec.hpp"

namespace wibotic_connector_can
{

class CanInterface
{
public:
  using SharedPtr = std::shared_ptr<CanInterface>;

  virtual ~CanInterface() = default;

  // Waits up to `timeout` for an extended data frame. Throws std::runtime_error when the
  // interface fails (e.g. it was removed).
  virtual std::optional<CanFrame> Read(std::chrono::milliseconds timeout) = 0;
  virtual void Write(const CanFrame & frame) = 0;
};

class SocketCan : public CanInterface
{
public:
  // Throws std::runtime_error if the interface cannot be opened.
  explicit SocketCan(const std::string & iface_name);
  ~SocketCan() override;

  SocketCan(const SocketCan &) = delete;
  SocketCan & operator=(const SocketCan &) = delete;

  std::optional<CanFrame> Read(std::chrono::milliseconds timeout) override;
  void Write(const CanFrame & frame) override;

private:
  int fd_ = -1;
  std::string iface_name_;
};

}  // namespace wibotic_connector_can

#endif  // WIBOTIC_CONNECTOR_CAN_SOCKET_CAN_HPP_
