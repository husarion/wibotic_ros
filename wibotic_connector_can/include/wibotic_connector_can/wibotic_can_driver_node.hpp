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

#ifndef WIBOTIC_CONNECTOR_CAN_WIBOTIC_CAN_DRIVER_NODE_HPP_
#define WIBOTIC_CONNECTOR_CAN_WIBOTIC_CAN_DRIVER_NODE_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "wibotic_msgs/msg/wibotic_info.hpp"

#include "wibotic_connector_can/socket_can.hpp"
#include "wibotic_connector_can/uavcan_codec.hpp"
#include "wibotic_connector_can/wibotic_connector_can_parameters.hpp"

namespace wibotic_connector_can
{

constexpr std::uint16_t kChargerEnableParamIndex = 28;

class WiboticCanDriverNode : public rclcpp::Node
{
public:
  using CanFactory = std::function<CanInterface::SharedPtr(const std::string & iface_name)>;

  // `can_factory` opens the interface named by the can_iface_name parameter.
  WiboticCanDriverNode(
    const std::string & node_name, const CanFactory & can_factory,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~WiboticCanDriverNode() override;

  // True once the CAN interface failed at runtime; the process should exit non-zero.
  bool InterfaceFailed() const { return interface_failed_; }

  // Writes ChargerEnable and waits for the charger's reply. Returns an error message on failure.
  std::optional<std::string> SetChargerEnabled(bool enable);

protected:
  void StopReceiveThread();
  void ReceiveLoop();
  void HandleFrame(const CanFrame & frame);
  void PublishWiboticInfo(const WiboticInfoData & info);
  void ChargerEnableCallback(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response);
  void DiagnoseReceiver(diagnostic_updater::DiagnosticStatusWrapper & status);

  std::shared_ptr<wibotic_connector_can::ParamListener> param_listener_;
  std::uint8_t node_id_;
  std::uint8_t receiver_node_id_;

  CanInterface::SharedPtr can_;
  TransferReassembler reassembler_;

  rclcpp::Publisher<wibotic_msgs::msg::WiboticInfo>::SharedPtr wibotic_info_pub_;
  rclcpp::CallbackGroup::SharedPtr service_callback_group_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr charger_enable_service_;
  diagnostic_updater::Updater diagnostic_updater_;

  std::mutex state_mutex_;
  std::condition_variable response_cv_;
  std::optional<GetSetResponse> last_response_;
  std::optional<rclcpp::Time> last_info_time_;
  std::optional<WiboticInfoData> last_info_;
  std::size_t charger_enable_failures_ = 0;
  // Copies of the reassembler's counters: the reassembler lives in the receive thread.
  std::atomic_size_t crc_errors_{0};
  std::atomic_size_t sequence_errors_{0};

  std::mutex request_mutex_;
  std::uint8_t next_transfer_id_ = 0;

  std::atomic_bool running_{true};
  std::atomic_bool interface_failed_{false};
  std::thread receive_thread_;
};

}  // namespace wibotic_connector_can

#endif  // WIBOTIC_CONNECTOR_CAN_WIBOTIC_CAN_DRIVER_NODE_HPP_
