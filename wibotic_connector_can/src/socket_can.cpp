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

#include "wibotic_connector_can/socket_can.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace wibotic_connector_can
{

namespace
{
std::runtime_error SystemError(const std::string & what)
{
  return std::runtime_error(what + ": " + std::strerror(errno));
}
}  // namespace

SocketCan::SocketCan(const std::string & iface_name) : iface_name_(iface_name)
{
  if (iface_name.empty() || iface_name.size() >= IFNAMSIZ) {
    throw std::runtime_error("Invalid CAN interface name '" + iface_name + "'");
  }

  fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
  if (fd_ < 0) {
    throw SystemError("Cannot create CAN socket");
  }

  const unsigned int if_index = ::if_nametoindex(iface_name.c_str());
  if (if_index == 0) {
    const auto error = SystemError("CAN interface '" + iface_name + "' not found");
    ::close(fd_);
    throw error;
  }

  can_filter filter{};
  filter.can_id = CAN_EFF_FLAG;
  filter.can_mask = CAN_EFF_FLAG | CAN_RTR_FLAG;
  if (::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0) {
    const auto error = SystemError("Cannot set CAN filter on '" + iface_name + "'");
    ::close(fd_);
    throw error;
  }

  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = static_cast<int>(if_index);
  if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
    const auto error = SystemError("Cannot bind to CAN interface '" + iface_name + "'");
    ::close(fd_);
    throw error;
  }
}

SocketCan::~SocketCan()
{
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

std::optional<CanFrame> SocketCan::Read(std::chrono::milliseconds timeout)
{
  pollfd pfd{fd_, POLLIN, 0};
  const int ready = ::poll(&pfd, 1, static_cast<int>(timeout.count()));
  if (ready < 0) {
    if (errno == EINTR) {
      return std::nullopt;
    }
    throw SystemError("poll on '" + iface_name_ + "' failed");
  }
  if (ready == 0) {
    return std::nullopt;
  }
  if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
    throw std::runtime_error("CAN interface '" + iface_name_ + "' went down");
  }

  can_frame raw{};
  const ssize_t n = ::read(fd_, &raw, sizeof(raw));
  if (n < 0) {
    if (errno == EAGAIN || errno == EINTR) {
      return std::nullopt;
    }
    throw SystemError("read on '" + iface_name_ + "' failed");
  }
  if (
    n != sizeof(raw) || !(raw.can_id & CAN_EFF_FLAG) || (raw.can_id & CAN_RTR_FLAG) ||
    raw.can_dlc > CAN_MAX_DLEN) {
    return std::nullopt;
  }

  CanFrame frame;
  frame.id = raw.can_id & CAN_EFF_MASK;
  frame.len = raw.can_dlc;
  std::memcpy(frame.data.data(), raw.data, raw.can_dlc);
  return frame;
}

void SocketCan::Write(const CanFrame & frame)
{
  if (frame.len > CAN_MAX_DLEN) {
    throw std::runtime_error("CAN frame longer than 8 bytes");
  }
  can_frame raw{};
  raw.can_id = (frame.id & CAN_EFF_MASK) | CAN_EFF_FLAG;
  raw.can_dlc = frame.len;
  std::memcpy(raw.data, frame.data.data(), frame.len);
  // Non-blocking: with nobody ACKing on the bus the send buffer fills up, and a blocking write
  // would hang the service callback forever.
  if (::send(fd_, &raw, sizeof(raw), MSG_DONTWAIT) != sizeof(raw)) {
    throw SystemError("write on '" + iface_name_ + "' failed");
  }
}

}  // namespace wibotic_connector_can
