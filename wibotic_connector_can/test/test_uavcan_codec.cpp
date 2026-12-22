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

#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "can_frames.hpp"
#include "wibotic_connector_can/uavcan_codec.hpp"

namespace wibotic_connector_can
{
namespace
{
using test::Frames;

std::optional<TransferReassembler::Transfer> PushAll(
  TransferReassembler & reassembler, const std::vector<std::string> & frames, Protocol protocol,
  std::uint64_t signature)
{
  std::optional<TransferReassembler::Transfer> result;
  for (const auto & frame : Frames(frames)) {
    if (auto transfer = reassembler.Push(frame, protocol, signature)) {
      result = std::move(transfer);
    }
  }
  return result;
}

TEST(Crc16CcittFalse, CheckValue)
{
  const std::string data = "123456789";
  EXPECT_EQ(
    Crc16CcittFalse(reinterpret_cast<const std::uint8_t *>(data.data()), data.size()), 0x29B1);
}

TEST(HalfToFloat, KnownValues)
{
  EXPECT_FLOAT_EQ(HalfToFloat(0x3C00), 1.0f);
  EXPECT_FLOAT_EQ(HalfToFloat(0xC000), -2.0f);
  EXPECT_FLOAT_EQ(HalfToFloat(0x0000), 0.0f);
  EXPECT_FLOAT_EQ(HalfToFloat(0x0001), std::ldexp(1.0f, -24));
  EXPECT_TRUE(std::isinf(HalfToFloat(0x7C00)));
  EXPECT_TRUE(std::isnan(HalfToFloat(0x7E00)));
}

TEST(FrameMatching, TellsProtocolsAndTypesApart)
{
  EXPECT_TRUE(dronecan::IsMessage(0x104EE812, dronecan::kWiboticInfoTypeId, 18));
  EXPECT_FALSE(dronecan::IsMessage(0x104EE812, dronecan::kWiboticInfoTypeId, 19));
  EXPECT_FALSE(dronecan::IsMessage(0x10044412, dronecan::kWiboticInfoTypeId, 18));  // BatteryInfo
  EXPECT_FALSE(dronecan::IsMessage(0x106FD212, dronecan::kWiboticInfoTypeId, 18));

  EXPECT_TRUE(cyphal::IsMessage(0x106FD212, cyphal::kWiboticInfoSubjectId, 18));
  EXPECT_FALSE(cyphal::IsMessage(0x107D5512, cyphal::kWiboticInfoSubjectId, 18));  // heartbeat
  EXPECT_FALSE(cyphal::IsMessage(0x104EE812, cyphal::kWiboticInfoSubjectId, 18));

  EXPECT_TRUE(dronecan::IsServiceResponse(0x180B1492, dronecan::kGetSetServiceId, 18, 20));
  EXPECT_FALSE(dronecan::IsServiceResponse(0x180B1492, dronecan::kGetSetServiceId, 18, 21));
  EXPECT_FALSE(dronecan::IsServiceResponse(0x180B9294, dronecan::kGetSetServiceId, 18, 20));
}

TEST(DroneCan, DecodesCapturedWiboticInfo)
{
  TransferReassembler reassembler;
  const auto transfer = PushAll(
    reassembler, test::kDroneCanInfoOffDock, Protocol::kDroneCan, dronecan::kWiboticInfoSignature);
  ASSERT_TRUE(transfer);
  const auto info = dronecan::DecodeWiboticInfo(transfer->payload);
  ASSERT_TRUE(info);

  EXPECT_EQ(info->protocol, Protocol::kDroneCan);
  EXPECT_NEAR(info->v_mon_batt, 35.84f, 0.01f);
  EXPECT_FLOAT_EQ(info->i_battery, 0.0f);
  EXPECT_NEAR(info->v_rect, 0.333f, 0.001f);
  EXPECT_NEAR(info->v_mon_charger, 0.0551f, 0.0001f);
  EXPECT_NEAR(info->t_board, 26.36f, 0.01f);
  EXPECT_FLOAT_EQ(info->i_charger, 0.0f);
  EXPECT_FLOAT_EQ(info->i_single_charger3, 0.0f);
  EXPECT_FALSE(info->cyphal_status);
  EXPECT_EQ(reassembler.crc_errors(), 0u);
}

TEST(Cyphal, DecodesCapturedWiboticInfoOffDock)
{
  TransferReassembler reassembler;
  const auto transfer = PushAll(reassembler, test::kCyphalInfoOffDock, Protocol::kCyphal, 0);
  ASSERT_TRUE(transfer);
  const auto info = cyphal::DecodeWiboticInfo(transfer->payload);
  ASSERT_TRUE(info);

  EXPECT_EQ(info->protocol, Protocol::kCyphal);
  EXPECT_NEAR(info->v_mon_batt, 35.86f, 0.01f);
  EXPECT_FLOAT_EQ(info->i_battery, 0.0f);
  EXPECT_NEAR(info->v_rect, 0.333f, 0.001f);
  EXPECT_NEAR(info->t_board, 26.36f, 0.01f);
  EXPECT_FLOAT_EQ(info->i_charger, 0.0f);
  EXPECT_TRUE(std::isnan(info->i_single_charger2));
  EXPECT_TRUE(std::isnan(info->i_single_charger3));
  EXPECT_EQ(info->cyphal_status, 0);
}

TEST(Cyphal, DecodesCapturedWiboticInfoWhileCharging)
{
  TransferReassembler reassembler;
  const auto transfer = PushAll(reassembler, test::kCyphalInfoCharging, Protocol::kCyphal, 0);
  ASSERT_TRUE(transfer);
  const auto info = cyphal::DecodeWiboticInfo(transfer->payload);
  ASSERT_TRUE(info);

  EXPECT_NEAR(info->v_mon_batt, 38.26f, 0.01f);
  EXPECT_NEAR(info->i_battery, 5.035f, 0.001f);
  EXPECT_NEAR(info->v_rect, 36.05f, 0.01f);
  EXPECT_NEAR(info->v_mon_charger, 38.63f, 0.01f);
  EXPECT_FLOAT_EQ(info->target_i_batt, 5.0f);
  EXPECT_NEAR(info->i_charger, 5.845f, 0.001f);
  EXPECT_NEAR(info->t_board, 49.28f, 0.01f);
  EXPECT_EQ(info->cyphal_status, 2);
}

TEST(TransferReassembler, RejectsCorruptedPayload)
{
  auto frames = Frames(test::kCyphalInfoCharging);
  frames[2].data[0] ^= 0x01;
  TransferReassembler reassembler;
  for (const auto & frame : frames) {
    EXPECT_FALSE(reassembler.Push(frame, Protocol::kCyphal, 0));
  }
  EXPECT_EQ(reassembler.crc_errors(), 1u);
}

TEST(TransferReassembler, RejectsWrongSignature)
{
  TransferReassembler reassembler;
  EXPECT_FALSE(PushAll(
    reassembler, test::kDroneCanInfoOffDock, Protocol::kDroneCan, dronecan::kGetSetSignature));
  EXPECT_EQ(reassembler.crc_errors(), 1u);
}

TEST(TransferReassembler, DropsTransferWithMissedStartAndRecovers)
{
  auto frames = Frames(test::kCyphalInfoCharging);
  TransferReassembler reassembler;
  for (std::size_t i = 1; i < frames.size(); ++i) {
    EXPECT_FALSE(reassembler.Push(frames[i], Protocol::kCyphal, 0));
  }
  EXPECT_GT(reassembler.sequence_errors(), 0u);
  EXPECT_TRUE(PushAll(reassembler, test::kCyphalInfoCharging, Protocol::kCyphal, 0));
}

TEST(TransferReassembler, DropsTransferWithLostMiddleFrame)
{
  auto frames = Frames(test::kCyphalInfoCharging);
  frames.erase(frames.begin() + 2);
  TransferReassembler reassembler;
  for (const auto & frame : frames) {
    EXPECT_FALSE(reassembler.Push(frame, Protocol::kCyphal, 0));
  }
  EXPECT_GT(reassembler.sequence_errors(), 0u);
}

TEST(TransferReassembler, RestartsOnNewStartFrame)
{
  auto frames = Frames(test::kCyphalInfoOffDock);
  TransferReassembler reassembler;
  EXPECT_FALSE(reassembler.Push(frames[0], Protocol::kCyphal, 0));
  EXPECT_FALSE(reassembler.Push(frames[1], Protocol::kCyphal, 0));
  EXPECT_TRUE(PushAll(reassembler, test::kCyphalInfoOffDock, Protocol::kCyphal, 0));
}

TEST(TransferReassembler, DropsTransferThatNeverEnds)
{
  TransferReassembler reassembler;
  auto frame = Frames(test::kCyphalInfoOffDock)[0];
  ASSERT_FALSE(reassembler.Push(frame, Protocol::kCyphal, 0));
  bool toggle = false;
  for (int i = 0; i < 20; ++i) {
    frame.data[frame.len - 1] = static_cast<std::uint8_t>((toggle ? 0x20 : 0x00) | 0x00);
    toggle = !toggle;
    EXPECT_FALSE(reassembler.Push(frame, Protocol::kCyphal, 0));
  }
  EXPECT_GT(reassembler.sequence_errors(), 0u);
  EXPECT_TRUE(PushAll(reassembler, test::kCyphalInfoOffDock, Protocol::kCyphal, 0));
}

TEST(FrameMatching, CyphalRejectsAnonymousAndReservedBit)
{
  EXPECT_FALSE(cyphal::IsMessage(0x106FD212 | (1u << 24), cyphal::kWiboticInfoSubjectId, 18));
  EXPECT_FALSE(cyphal::IsMessage(0x106FD212 | 0x80, cyphal::kWiboticInfoSubjectId, 18));
}

TEST(TransferReassembler, KeepsSessionsPerCanId)
{
  const auto v0 = Frames(test::kDroneCanInfoOffDock);
  const auto v1 = Frames(test::kCyphalInfoOffDock);
  TransferReassembler reassembler;
  int completed = 0;
  for (std::size_t i = 0; i < v1.size(); ++i) {
    if (i < v0.size()) {
      completed +=
        reassembler.Push(v0[i], Protocol::kDroneCan, dronecan::kWiboticInfoSignature).has_value();
    }
    completed += reassembler.Push(v1[i], Protocol::kCyphal, 0).has_value();
  }
  EXPECT_EQ(completed, 2);
}

TEST(DroneCan, EncodesGetSetLikeLibuavcan)
{
  const auto disable = dronecan::EncodeGetSetIntegerRequest(28, 0, 20, 18, 0);
  const auto enable = dronecan::EncodeGetSetIntegerRequest(28, 1, 20, 18, 1);
  const auto expected_disable = Frames(test::kGetSetDisableRequestTid0);
  const auto expected_enable = Frames(test::kGetSetEnableRequestTid1);

  ASSERT_EQ(disable.size(), expected_disable.size());
  ASSERT_EQ(enable.size(), expected_enable.size());
  for (std::size_t i = 0; i < disable.size(); ++i) {
    EXPECT_EQ(disable[i].id, expected_disable[i].id);
    EXPECT_EQ(disable[i].len, expected_disable[i].len);
    EXPECT_EQ(disable[i].data, expected_disable[i].data);
    EXPECT_EQ(enable[i].id, expected_enable[i].id);
    EXPECT_EQ(enable[i].len, expected_enable[i].len);
    EXPECT_EQ(enable[i].data, expected_enable[i].data);
  }
}

TEST(DroneCan, DecodesCapturedGetSetResponses)
{
  TransferReassembler reassembler;
  const auto enabled = PushAll(
    reassembler, test::kGetSetEnableResponseTid1, Protocol::kDroneCan, dronecan::kGetSetSignature);
  ASSERT_TRUE(enabled);
  const auto enabled_response = dronecan::DecodeGetSetResponse(
    enabled->payload, 18, enabled->transfer_id);
  EXPECT_EQ(enabled_response.transfer_id, 1);
  EXPECT_EQ(enabled_response.integer_value, 1);

  const auto disabled = PushAll(
    reassembler, test::kGetSetDisableResponseTid0, Protocol::kDroneCan, dronecan::kGetSetSignature);
  ASSERT_TRUE(disabled);
  const auto disabled_response = dronecan::DecodeGetSetResponse(
    disabled->payload, 18, disabled->transfer_id);
  EXPECT_EQ(disabled_response.transfer_id, 0);
  EXPECT_EQ(disabled_response.integer_value, 0);
}

TEST(Decoders, RejectShortPayloads)
{
  EXPECT_FALSE(dronecan::DecodeWiboticInfo(std::vector<std::uint8_t>(17)));
  EXPECT_FALSE(cyphal::DecodeWiboticInfo(std::vector<std::uint8_t>(28)));
}

}  // namespace
}  // namespace wibotic_connector_can
