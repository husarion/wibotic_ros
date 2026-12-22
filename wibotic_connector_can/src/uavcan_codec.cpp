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

#include "wibotic_connector_can/uavcan_codec.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace wibotic_connector_can
{

namespace
{
constexpr std::uint8_t kTailStart = 0x80;
constexpr std::uint8_t kTailEnd = 0x40;
constexpr std::uint8_t kTailToggle = 0x20;
constexpr std::uint8_t kTransferIdMask = 0x1F;
constexpr std::uint8_t kNodeIdMask = 0x7F;
// The longest transfer we decode is 31 bytes; anything longer is dropped, so a faulty sender
// cannot grow the buffer without bound.
constexpr std::size_t kMaxTransferBytes = 64;

std::uint16_t ReadU16(const std::uint8_t * p) { return p[0] | (p[1] << 8); }

std::uint32_t ReadU32(const std::uint8_t * p)
{
  return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
         (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

float ReadF32(const std::uint8_t * p)
{
  const std::uint32_t bits = ReadU32(p);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

std::uint16_t DroneCanTransferCrc(std::uint64_t signature, const std::vector<std::uint8_t> & data)
{
  std::array<std::uint8_t, 8> sig_bytes;
  for (std::size_t i = 0; i < sig_bytes.size(); ++i) {
    sig_bytes[i] = static_cast<std::uint8_t>(signature >> (8 * i));
  }
  const auto crc = Crc16CcittFalse(sig_bytes.data(), sig_bytes.size());
  return Crc16CcittFalse(data.data(), data.size(), crc);
}
}  // namespace

std::uint16_t Crc16CcittFalse(const std::uint8_t * data, std::size_t size, std::uint16_t crc)
{
  for (std::size_t i = 0; i < size; ++i) {
    crc ^= static_cast<std::uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<std::uint16_t>(crc << 1);
    }
  }
  return crc;
}

float HalfToFloat(std::uint16_t half)
{
  const int exponent = (half >> 10) & 0x1F;
  const int mantissa = half & 0x3FF;
  const float sign = (half & 0x8000) ? -1.0f : 1.0f;
  if (exponent == 0) {
    return sign * std::ldexp(static_cast<float>(mantissa), -24);
  }
  if (exponent == 0x1F) {
    return mantissa ? std::numeric_limits<float>::quiet_NaN()
                    : sign * std::numeric_limits<float>::infinity();
  }
  return sign * std::ldexp(static_cast<float>(mantissa + 1024), exponent - 25);
}

std::optional<TransferReassembler::Transfer> TransferReassembler::Push(
  const CanFrame & frame, Protocol protocol, std::uint64_t signature)
{
  if (frame.len < 1 || frame.len > frame.data.size()) {
    ++sequence_errors_;
    return std::nullopt;
  }

  const std::uint8_t tail = frame.data[frame.len - 1];
  const bool start = tail & kTailStart;
  const bool end = tail & kTailEnd;
  const bool toggle = tail & kTailToggle;
  const std::uint8_t transfer_id = tail & kTransferIdMask;
  const bool first_toggle = protocol == Protocol::kCyphal;
  const auto key = std::make_tuple(protocol, frame.id);
  const auto data_begin = frame.data.begin();
  const auto data_end = frame.data.begin() + frame.len - 1;

  if (start) {
    sessions_.erase(key);
    if (toggle != first_toggle) {
      ++sequence_errors_;
      return std::nullopt;
    }
    if (end) {
      return Transfer{protocol, frame.id, transfer_id, {data_begin, data_end}};
    }
    sessions_[key] = Session{transfer_id, !toggle, {data_begin, data_end}};
    return std::nullopt;
  }

  auto it = sessions_.find(key);
  if (it == sessions_.end()) {
    // A transfer whose start frame we missed, e.g. right after opening the socket.
    ++sequence_errors_;
    return std::nullopt;
  }
  Session & session = it->second;
  if (session.transfer_id != transfer_id || session.next_toggle != toggle) {
    ++sequence_errors_;
    sessions_.erase(it);
    return std::nullopt;
  }
  if (session.buffer.size() + frame.len - 1 > kMaxTransferBytes) {
    ++sequence_errors_;
    sessions_.erase(it);
    return std::nullopt;
  }
  session.buffer.insert(session.buffer.end(), data_begin, data_end);
  session.next_toggle = !session.next_toggle;
  if (!end) {
    return std::nullopt;
  }

  std::vector<std::uint8_t> buffer = std::move(session.buffer);
  sessions_.erase(it);
  if (buffer.size() < 2) {
    ++crc_errors_;
    return std::nullopt;
  }

  std::vector<std::uint8_t> payload;
  bool crc_ok = false;
  if (protocol == Protocol::kDroneCan) {
    const std::uint16_t expected = ReadU16(buffer.data());
    payload.assign(buffer.begin() + 2, buffer.end());
    crc_ok = DroneCanTransferCrc(signature, payload) == expected;
  } else {
    crc_ok = Crc16CcittFalse(buffer.data(), buffer.size()) == 0;
    payload.assign(buffer.begin(), buffer.end() - 2);
  }
  if (!crc_ok) {
    ++crc_errors_;
    return std::nullopt;
  }
  return Transfer{protocol, frame.id, transfer_id, std::move(payload)};
}

namespace dronecan
{
namespace
{
constexpr std::uint32_t kServiceNotMessage = 0x80;
constexpr std::uint32_t kRequestNotResponse = 0x8000;
constexpr std::uint8_t kValueTagInteger = 1;
}  // namespace

bool IsMessage(std::uint32_t can_id, std::uint16_t type_id, std::uint8_t source_node_id)
{
  return !(can_id & kServiceNotMessage) && ((can_id >> 8) & 0xFFFF) == type_id &&
         (can_id & kNodeIdMask) == source_node_id;
}

bool IsServiceResponse(
  std::uint32_t can_id, std::uint8_t service_id, std::uint8_t source_node_id,
  std::uint8_t destination_node_id)
{
  return (can_id & kServiceNotMessage) && !(can_id & kRequestNotResponse) &&
         ((can_id >> 16) & 0xFF) == service_id &&
         ((can_id >> 8) & kNodeIdMask) == destination_node_id &&
         (can_id & kNodeIdMask) == source_node_id;
}

std::optional<WiboticInfoData> DecodeWiboticInfo(const std::vector<std::uint8_t> & payload)
{
  // 20200.WiBoticInfo.uavcan: nine float16 fields.
  if (payload.size() < 18) {
    return std::nullopt;
  }
  const auto field = [&payload](std::size_t i) { return HalfToFloat(ReadU16(&payload[2 * i])); };
  WiboticInfoData info;
  info.protocol = Protocol::kDroneCan;
  info.v_mon_batt = field(0);
  info.i_battery = field(1);
  info.v_rect = field(2);
  info.v_mon_charger = field(3);
  info.t_board = field(4);
  info.target_i_batt = field(5);
  info.i_charger = field(6);
  info.i_single_charger2 = field(7);
  info.i_single_charger3 = field(8);
  return info;
}

std::vector<CanFrame> EncodeGetSetIntegerRequest(
  std::uint16_t index, std::int64_t value, std::uint8_t source_node_id,
  std::uint8_t destination_node_id, std::uint8_t transfer_id)
{
  // uavcan.protocol.param.GetSet request: uint13 index, Value union (3-bit tag, int64), empty
  // name. Bit layout checked against a request captured from the libuavcan node.
  std::vector<std::uint8_t> payload;
  payload.push_back(static_cast<std::uint8_t>(index & 0xFF));
  payload.push_back(static_cast<std::uint8_t>(((index >> 8) & 0x1F) << 3 | kValueTagInteger));
  const auto raw = static_cast<std::uint64_t>(value);
  for (int i = 0; i < 8; ++i) {
    payload.push_back(static_cast<std::uint8_t>(raw >> (8 * i)));
  }

  const std::uint16_t crc = DroneCanTransferCrc(kGetSetSignature, payload);
  std::vector<std::uint8_t> stream{
    static_cast<std::uint8_t>(crc & 0xFF), static_cast<std::uint8_t>(crc >> 8)};
  stream.insert(stream.end(), payload.begin(), payload.end());

  const std::uint32_t can_id = static_cast<std::uint32_t>(kServicePriority) << 24 |
                               static_cast<std::uint32_t>(kGetSetServiceId) << 16 |
                               kRequestNotResponse |
                               static_cast<std::uint32_t>(destination_node_id & kNodeIdMask) << 8 |
                               kServiceNotMessage | (source_node_id & kNodeIdMask);

  std::vector<CanFrame> frames;
  bool toggle = false;
  for (std::size_t offset = 0; offset < stream.size(); offset += 7) {
    const std::size_t chunk = std::min<std::size_t>(7, stream.size() - offset);
    CanFrame frame;
    frame.id = can_id;
    std::memcpy(frame.data.data(), &stream[offset], chunk);
    std::uint8_t tail = transfer_id & kTransferIdMask;
    if (offset == 0) tail |= kTailStart;
    if (offset + chunk == stream.size()) tail |= kTailEnd;
    if (toggle) tail |= kTailToggle;
    frame.data[chunk] = tail;
    frame.len = static_cast<std::uint8_t>(chunk + 1);
    frames.push_back(frame);
    toggle = !toggle;
  }
  return frames;
}

GetSetResponse DecodeGetSetResponse(
  const std::vector<std::uint8_t> & payload, std::uint8_t source_node_id, std::uint8_t transfer_id)
{
  GetSetResponse response;
  response.source_node_id = source_node_id;
  response.transfer_id = transfer_id;
  // void5 + Value union tag in the first byte, then the int64 value.
  if (payload.size() >= 9 && (payload[0] & 0x07) == kValueTagInteger) {
    std::uint64_t raw = 0;
    for (int i = 0; i < 8; ++i) {
      raw |= static_cast<std::uint64_t>(payload[1 + i]) << (8 * i);
    }
    response.integer_value = static_cast<std::int64_t>(raw);
  }
  return response;
}
}  // namespace dronecan

namespace cyphal
{
namespace
{
constexpr std::uint32_t kServiceNotMessage = 1u << 25;
constexpr std::uint32_t kAnonymous = 1u << 24;
constexpr std::uint32_t kReservedBit7 = 1u << 7;
constexpr std::uint32_t kReservedBitsMask = 0x7u << 21;
constexpr std::uint32_t kReservedBitsMessage = 0x3u << 21;
constexpr std::size_t kWiboticInfoSize = 29;
}  // namespace

bool IsMessage(std::uint32_t can_id, std::uint16_t subject_id, std::uint8_t source_node_id)
{
  return !(can_id & (kServiceNotMessage | kAnonymous | kReservedBit7)) &&
         (can_id & kReservedBitsMask) == kReservedBitsMessage &&
         ((can_id >> 8) & 0x1FFF) == subject_id && (can_id & kNodeIdMask) == source_node_id;
}

std::optional<WiboticInfoData> DecodeWiboticInfo(const std::vector<std::uint8_t> & payload)
{
  // dsdl_wibotic.WiBoticInfo.1.0 is not published by WiBotic. Layout mapped from live captures
  // on and off the dock: seven float32 fields, then one undocumented byte.
  if (payload.size() < kWiboticInfoSize) {
    return std::nullopt;
  }
  WiboticInfoData info;
  info.protocol = Protocol::kCyphal;
  info.v_mon_batt = ReadF32(&payload[0]);
  info.i_battery = ReadF32(&payload[4]);
  info.v_rect = ReadF32(&payload[8]);
  info.v_mon_charger = ReadF32(&payload[12]);
  info.target_i_batt = ReadF32(&payload[16]);
  info.i_charger = ReadF32(&payload[20]);
  info.t_board = ReadF32(&payload[24]);
  info.cyphal_status = payload[28];
  return info;
}
}  // namespace cyphal

}  // namespace wibotic_connector_can
