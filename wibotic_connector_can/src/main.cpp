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

#include <iostream>
#include <memory>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>

#include "wibotic_connector_can/socket_can.hpp"
#include "wibotic_connector_can/wibotic_can_driver_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    auto node = std::make_shared<wibotic_connector_can::WiboticCanDriverNode>(
      "wibotic_can_driver", [](const std::string & iface_name) {
        return std::make_shared<wibotic_connector_can::SocketCan>(iface_name);
      });
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    exit_code = node->InterfaceFailed() ? 1 : 0;
  } catch (const std::exception & e) {
    std::cerr << "[wibotic_can_driver] " << e.what() << std::endl;
    exit_code = 1;
  }

  rclcpp::shutdown();
  return exit_code;
}
