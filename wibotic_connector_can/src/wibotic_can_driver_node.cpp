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

#include "wibotic_connector_can/wibotic_can_driver_node.hpp"

#include <chrono>
#include <stdexcept>

namespace wibotic_connector_can
{

namespace
{
constexpr auto kReadTimeout = std::chrono::milliseconds(100);

const char * ProtocolName(Protocol protocol)
{
  return protocol == Protocol::kCyphal ? "Cyphal (UAVCAN v1)" : "DroneCAN (UAVCAN v0)";
}
}  // namespace

WiboticCanDriverNode::WiboticCanDriverNode(
  const std::string & node_name, const CanFactory & can_factory,
  const rclcpp::NodeOptions & options)
: rclcpp::Node(node_name, options), diagnostic_updater_(this)
{
  RCLCPP_INFO(this->get_logger(), "Initializing node.");

  param_listener_ =
    std::make_shared<wibotic_connector_can::ParamListener>(this->get_node_parameters_interface());
  const auto params = param_listener_->get_params();

  can_ = can_factory(params.can_iface_name);
  if (!can_) {
    throw std::runtime_error("CAN interface is not initialized.");
  }
  node_id_ = static_cast<std::uint8_t>(params.uavcan_node_id);
  receiver_node_id_ = static_cast<std::uint8_t>(params.receiver_node_id);

  wibotic_info_pub_ = this->create_publisher<wibotic_msgs::msg::WiboticInfo>("wibotic_info", 10);
  // A charger enable call can wait for the receiver for seconds; keep it off the group of
  // the diagnostics timer.
  service_callback_group_ =
    this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  charger_enable_service_ = this->create_service<std_srvs::srv::SetBool>(
    "wibotic_charger_enable",
    std::bind(
      &WiboticCanDriverNode::ChargerEnableCallback, this, std::placeholders::_1,
      std::placeholders::_2),
    rclcpp::ServicesQoS(), service_callback_group_);

  diagnostic_updater_.setHardwareID("wibotic_receiver");
  diagnostic_updater_.add("WiBotic receiver", this, &WiboticCanDriverNode::DiagnoseReceiver);

  receive_thread_ = std::thread(&WiboticCanDriverNode::ReceiveLoop, this);

  // The destructor does not run when the constructor throws; join the thread here instead.
  try {
    if (params.charger_enable_on_start != "keep") {
      const bool enable = params.charger_enable_on_start == "enable";
      if (const auto error = SetChargerEnabled(enable)) {
        RCLCPP_WARN_STREAM(
          this->get_logger(),
          "Could not " << (enable ? "enable" : "disable") << " the charger on start: " << *error);
      }
    }
  } catch (...) {
    StopReceiveThread();
    throw;
  }

  RCLCPP_INFO(this->get_logger(), "Node initialized successfully.");
}

WiboticCanDriverNode::~WiboticCanDriverNode() { StopReceiveThread(); }

void WiboticCanDriverNode::StopReceiveThread()
{
  running_ = false;
  if (receive_thread_.joinable()) {
    receive_thread_.join();
  }
}

void WiboticCanDriverNode::ReceiveLoop()
{
  while (running_ && rclcpp::ok()) {
    try {
      if (const auto frame = can_->Read(kReadTimeout)) {
        HandleFrame(*frame);
        crc_errors_ = reassembler_.crc_errors();
        sequence_errors_ = reassembler_.sequence_errors();
      }
    } catch (const std::runtime_error & e) {
      RCLCPP_FATAL_STREAM(this->get_logger(), "CAN interface failed: " << e.what());
      interface_failed_ = true;
      rclcpp::shutdown();
      return;
    }
  }
}

void WiboticCanDriverNode::HandleFrame(const CanFrame & frame)
{
  if (dronecan::IsMessage(frame.id, dronecan::kWiboticInfoTypeId, receiver_node_id_)) {
    if (
      const auto transfer = reassembler_.Push(
        frame, Protocol::kDroneCan, dronecan::kWiboticInfoSignature)) {
      if (const auto info = dronecan::DecodeWiboticInfo(transfer->payload)) {
        PublishWiboticInfo(*info);
      }
    }
  } else if (cyphal::IsMessage(frame.id, cyphal::kWiboticInfoSubjectId, receiver_node_id_)) {
    if (const auto transfer = reassembler_.Push(frame, Protocol::kCyphal, 0)) {
      if (const auto info = cyphal::DecodeWiboticInfo(transfer->payload)) {
        PublishWiboticInfo(*info);
      }
    }
  } else if (dronecan::IsServiceResponse(
               frame.id, dronecan::kGetSetServiceId, receiver_node_id_, node_id_)) {
    if (
      const auto transfer = reassembler_.Push(
        frame, Protocol::kDroneCan, dronecan::kGetSetSignature)) {
      const auto response = dronecan::DecodeGetSetResponse(
        transfer->payload, receiver_node_id_, transfer->transfer_id);
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        last_response_ = response;
      }
      response_cv_.notify_all();
    }
  }
}

void WiboticCanDriverNode::PublishWiboticInfo(const WiboticInfoData & info)
{
  wibotic_msgs::msg::WiboticInfo msg;
  msg.header.stamp = this->now();
  msg.header.frame_id = "wibotic_receiver";
  msg.v_mon_batt = info.v_mon_batt;
  msg.i_battery = info.i_battery;
  msg.v_rect = info.v_rect;
  msg.v_mon_charger = info.v_mon_charger;
  msg.t_board = info.t_board;
  msg.target_i_batt = info.target_i_batt;
  msg.i_charger = info.i_charger;
  msg.i_single_charger2 = info.i_single_charger2;
  msg.i_single_charger3 = info.i_single_charger3;

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_info_time_ = msg.header.stamp;
    last_info_ = info;
  }
  wibotic_info_pub_->publish(msg);
}

std::optional<std::string> WiboticCanDriverNode::SetChargerEnabled(bool enable)
{
  std::lock_guard<std::mutex> request_lock(request_mutex_);
  const auto params = param_listener_->get_params();
  const auto timeout = std::chrono::duration<double>(params.service_call_timeout);

  for (int attempt = 0; attempt < params.max_service_call_retries; ++attempt) {
    const std::uint8_t transfer_id = next_transfer_id_;
    next_transfer_id_ = (next_transfer_id_ + 1) & 0x1F;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_response_.reset();
    }
    try {
      for (const auto & frame : dronecan::EncodeGetSetIntegerRequest(
             kChargerEnableParamIndex, enable ? 1 : 0, node_id_, receiver_node_id_, transfer_id)) {
        can_->Write(frame);
      }
    } catch (const std::runtime_error & e) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      ++charger_enable_failures_;
      return std::string("CAN write failed: ") + e.what();
    }

    std::unique_lock<std::mutex> lock(state_mutex_);
    const bool replied = response_cv_.wait_for(lock, timeout, [this, transfer_id] {
      return last_response_ && last_response_->transfer_id == transfer_id;
    });
    if (!replied) {
      continue;
    }
    if (last_response_->integer_value != static_cast<std::int64_t>(enable)) {
      ++charger_enable_failures_;
      return std::string("charger replied with ChargerEnable = ") +
             (last_response_->integer_value ? std::to_string(*last_response_->integer_value)
                                            : std::string("a non-integer value"));
    }
    return std::nullopt;
  }

  std::lock_guard<std::mutex> lock(state_mutex_);
  ++charger_enable_failures_;
  return "no reply from the charger after " + std::to_string(params.max_service_call_retries) +
         " attempts";
}

void WiboticCanDriverNode::ChargerEnableCallback(
  const std_srvs::srv::SetBool::Request::SharedPtr request,
  std_srvs::srv::SetBool::Response::SharedPtr response)
{
  if (const auto error = SetChargerEnabled(request->data)) {
    response->success = false;
    response->message = "Failed to change charger state: " + *error;
    RCLCPP_ERROR_STREAM(this->get_logger(), response->message);
    return;
  }
  response->success = true;
  response->message = "Charger correctly changed state.";
}

void WiboticCanDriverNode::DiagnoseReceiver(diagnostic_updater::DiagnosticStatusWrapper & status)
{
  const auto params = param_listener_->get_params();
  std::lock_guard<std::mutex> lock(state_mutex_);

  status.add("CRC errors", crc_errors_.load());
  status.add("Frame sequence errors", sequence_errors_.load());
  status.add("Charger enable failures", charger_enable_failures_);

  if (!last_info_time_) {
    status.summary(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "No WiBoticInfo received. Check the CAN wiring, bitrate and the receiver's power.");
    return;
  }

  const double age = (this->now() - *last_info_time_).seconds();
  status.add("Protocol", ProtocolName(last_info_->protocol));
  status.add("Last WiBoticInfo age (s)", age);
  if (last_info_->cyphal_status) {
    status.add("Cyphal status byte", static_cast<int>(*last_info_->cyphal_status));
  }

  if (age > params.data_timeout) {
    status.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "WiBoticInfo is stale.");
    return;
  }
  status.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Receiving WiBoticInfo.");
}

}  // namespace wibotic_connector_can
