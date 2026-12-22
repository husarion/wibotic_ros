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

#ifndef WIBOTIC_CONNECTOR_CAN_UAVCAN_CODEC_HPP_
#define WIBOTIC_CONNECTOR_CAN_UAVCAN_CODEC_HPP_

#include <array>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <tuple>
#include <vector>

namespace wibotic_connector_can
{

struct CanFrame
{
  std::uint32_t id = 0;  // 29-bit extended ID
  std::uint8_t len = 0;
  std::array<std::uint8_t, 8> data{};
};

enum class Protocol { kDroneCan, kCyphal };

// The WiBotic Onboard Charger (OC) speaks DroneCAN (UAVCAN v0) after power-up and switches to
// Cyphal (UAVCAN v1) for good once it sees certain traffic, e.g. any v0 param.GetSet request
// (measured on a WCH01, see README). Telemetry therefore has to be decoded in both protocols.
struct WiboticInfoData
{
  static constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

  Protocol protocol = Protocol::kDroneCan;
  float v_mon_batt = kNaN;
  float i_battery = kNaN;
  float v_rect = kNaN;
  float v_mon_charger = kNaN;
  float t_board = kNaN;
  float target_i_batt = kNaN;
  float i_charger = kNaN;
  float i_single_charger2 = kNaN;
  float i_single_charger3 = kNaN;
  // Last byte of the Cyphal message, undocumented (0 off the dock, 2 while charging).
  std::optional<std::uint8_t> cyphal_status;
};

struct GetSetResponse
{
  std::uint8_t source_node_id = 0;
  std::uint8_t transfer_id = 0;
  std::optional<std::int64_t> integer_value;
};

std::uint16_t Crc16CcittFalse(
  const std::uint8_t * data, std::size_t size, std::uint16_t crc = 0xFFFF);

float HalfToFloat(std::uint16_t half);

// Reassembles single- and multi-frame transfers of both protocols. The tail byte layout is the
// same in both (SOT, EOT, toggle, 5-bit transfer ID); they differ in the toggle start value and in
// where the CRC lives.
class TransferReassembler
{
public:
  struct Transfer
  {
    Protocol protocol;
    std::uint32_t can_id;
    std::uint8_t transfer_id;
    std::vector<std::uint8_t> payload;
  };

  // `signature` is the DroneCAN data type signature (seeds the multi-frame CRC); ignored for
  // Cyphal. Returns a transfer when the frame completes one with a valid CRC.
  std::optional<Transfer> Push(const CanFrame & frame, Protocol protocol, std::uint64_t signature);

  std::size_t crc_errors() const { return crc_errors_; }
  std::size_t sequence_errors() const { return sequence_errors_; }

private:
  struct Session
  {
    std::uint8_t transfer_id = 0;
    bool next_toggle = false;
    std::vector<std::uint8_t> buffer;
  };

  std::map<std::tuple<Protocol, std::uint32_t>, Session> sessions_;
  std::size_t crc_errors_ = 0;
  std::size_t sequence_errors_ = 0;
};

namespace dronecan
{
constexpr std::uint16_t kWiboticInfoTypeId = 20200;
constexpr std::uint64_t kWiboticInfoSignature = 0xD7EF2EACD772E948ULL;
constexpr std::uint8_t kGetSetServiceId = 11;
constexpr std::uint64_t kGetSetSignature = 0xA7B622F939D1A4D5ULL;
constexpr std::uint8_t kServicePriority = 0x18;

bool IsMessage(std::uint32_t can_id, std::uint16_t type_id, std::uint8_t source_node_id);
bool IsServiceResponse(
  std::uint32_t can_id, std::uint8_t service_id, std::uint8_t source_node_id,
  std::uint8_t destination_node_id);

std::optional<WiboticInfoData> DecodeWiboticInfo(const std::vector<std::uint8_t> & payload);

// param.GetSet request writing an integer parameter by index; split into CAN frames.
std::vector<CanFrame> EncodeGetSetIntegerRequest(
  std::uint16_t index, std::int64_t value, std::uint8_t source_node_id,
  std::uint8_t destination_node_id, std::uint8_t transfer_id);

GetSetResponse DecodeGetSetResponse(
  const std::vector<std::uint8_t> & payload, std::uint8_t source_node_id, std::uint8_t transfer_id);
}  // namespace dronecan

namespace cyphal
{
constexpr std::uint16_t kWiboticInfoSubjectId = 4050;

bool IsMessage(std::uint32_t can_id, std::uint16_t subject_id, std::uint8_t source_node_id);

std::optional<WiboticInfoData> DecodeWiboticInfo(const std::vector<std::uint8_t> & payload);
}  // namespace cyphal

}  // namespace wibotic_connector_can

#endif  // WIBOTIC_CONNECTOR_CAN_UAVCAN_CODEC_HPP_
