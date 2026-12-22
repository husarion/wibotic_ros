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

#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "wibotic_msgs/msg/wibotic_info.hpp"

#include "can_frames.hpp"
#include "wibotic_connector_can/wibotic_can_driver_node.hpp"

namespace wibotic_connector_can
{
namespace
{
using namespace std::chrono_literals;

// Plays back queued frames and, when enabled, answers ChargerEnable writes like the receiver.
class FakeCan : public CanInterface
{
public:
  std::optional<CanFrame> Read(std::chrono::milliseconds timeout) override
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!rx_.empty()) {
        const auto frame = rx_.front();
        rx_.pop_front();
        return frame;
      }
    }
    std::this_thread::sleep_for(std::min(timeout, std::chrono::milliseconds(5)));
    return std::nullopt;
  }

  void Write(const CanFrame & frame) override
  {
    if (fail_writes_) {
      throw std::runtime_error("No buffer space available");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    written_.push_back(frame);
    const std::uint8_t tail = frame.data[frame.len - 1];
    if (!respond_ || !(tail & 0x40)) {
      return;
    }
    // The request's last frame: reply with a captured response carrying its transfer ID. The
    // transfer CRC does not cover the transfer ID, so only the tail bytes change.
    const std::uint8_t transfer_id = tail & 0x1F;
    bool enable = written_.size() >= 2 && written_[written_.size() - 2].data[4] == 0x01;
    if (reply_opposite_) {
      enable = !enable;
    }
    for (auto response : test::Frames(
           enable ? test::kGetSetEnableResponseTid1 : test::kGetSetDisableResponseTid0)) {
      auto & response_tail = response.data[response.len - 1];
      response_tail = static_cast<std::uint8_t>((response_tail & 0xE0) | transfer_id);
      rx_.push_back(response);
    }
  }

  void Queue(const std::vector<std::string> & frames)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & frame : test::Frames(frames)) {
      rx_.push_back(frame);
    }
  }

  std::vector<CanFrame> Written()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return written_;
  }

  void SetRespond(bool respond) { respond_ = respond; }
  void SetFailWrites(bool fail) { fail_writes_ = fail; }
  void SetReplyOpposite(bool opposite) { reply_opposite_ = opposite; }

private:
  std::mutex mutex_;
  std::deque<CanFrame> rx_;
  std::vector<CanFrame> written_;
  std::atomic_bool respond_{true};
  std::atomic_bool fail_writes_{false};
  std::atomic_bool reply_opposite_{false};
};

class TestWiboticCanDriverNode : public ::testing::Test
{
protected:
  void SetUp() override { can_ = std::make_shared<FakeCan>(); }

  void TearDown() override
  {
    if (executor_) {
      executor_->cancel();
    }
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
  }

  void CreateNode(const std::vector<rclcpp::Parameter> & parameters = {})
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    node_ = std::make_shared<WiboticCanDriverNode>(
      "wibotic_can_driver",
      [this](const std::string & iface_name) {
        iface_name_ = iface_name;
        return can_;
      },
      options);
    test_node_ = std::make_shared<rclcpp::Node>("test_node");
    info_sub_ = test_node_->create_subscription<wibotic_msgs::msg::WiboticInfo>(
      "wibotic_info", 10, [this](const wibotic_msgs::msg::WiboticInfo::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(msgs_mutex_);
        msgs_.push_back(*msg);
      });
    executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor_->add_node(node_);
    executor_->add_node(test_node_);
    spin_thread_ = std::thread([this] { executor_->spin(); });
    // cancel() before spin() starts is lost, and TearDown would then hang on join.
    while (!executor_->is_spinning()) {
      std::this_thread::sleep_for(1ms);
    }
  }

  bool WaitForMessages(std::size_t count, std::chrono::milliseconds timeout = 3s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(msgs_mutex_);
        if (msgs_.size() >= count) {
          return true;
        }
      }
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  std::shared_ptr<FakeCan> can_;
  std::string iface_name_;
  std::shared_ptr<WiboticCanDriverNode> node_;
  rclcpp::Node::SharedPtr test_node_;
  rclcpp::Subscription<wibotic_msgs::msg::WiboticInfo>::SharedPtr info_sub_;
  rclcpp::Executor::SharedPtr executor_;
  std::thread spin_thread_;
  std::mutex msgs_mutex_;
  std::vector<wibotic_msgs::msg::WiboticInfo> msgs_;
};

TEST_F(TestWiboticCanDriverNode, OpensConfiguredInterface)
{
  CreateNode({rclcpp::Parameter("can_iface_name", "wch_can")});
  EXPECT_EQ(iface_name_, "wch_can");
}

TEST_F(TestWiboticCanDriverNode, SendsNothingOnStartByDefault)
{
  CreateNode();
  std::this_thread::sleep_for(100ms);
  EXPECT_TRUE(can_->Written().empty());
}

TEST_F(TestWiboticCanDriverNode, PublishesWiboticInfoAcrossProtocolSwitch)
{
  CreateNode();
  // Wait for discovery, so that no message is published before the subscription matches.
  for (int i = 0; i < 100 && node_->count_subscribers("wibotic_info") == 0; ++i) {
    std::this_thread::sleep_for(10ms);
  }
  can_->Queue(test::kDroneCanInfoOffDock);
  ASSERT_TRUE(WaitForMessages(1));
  can_->Queue(test::kCyphalInfoCharging);
  ASSERT_TRUE(WaitForMessages(2));

  std::lock_guard<std::mutex> lock(msgs_mutex_);
  EXPECT_NEAR(msgs_[0].v_mon_batt, 35.84f, 0.01f);
  EXPECT_FLOAT_EQ(msgs_[0].i_single_charger2, 0.0f);
  EXPECT_NEAR(msgs_[1].i_charger, 5.845f, 0.001f);
  EXPECT_TRUE(std::isnan(msgs_[1].i_single_charger2));
  EXPECT_EQ(msgs_[1].header.frame_id, "wibotic_receiver");
}

TEST_F(TestWiboticCanDriverNode, ChargerEnableServiceWritesAndConfirms)
{
  CreateNode();
  auto client = test_node_->create_client<std_srvs::srv::SetBool>("wibotic_charger_enable");
  ASSERT_TRUE(client->wait_for_service(3s));

  for (const bool enable : {false, true}) {
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = enable;
    auto future = client->async_send_request(request);
    ASSERT_EQ(future.wait_for(3s), std::future_status::ready);
    EXPECT_TRUE(future.get()->success) << future.get()->message;
  }

  const auto written = can_->Written();
  ASSERT_EQ(written.size(), 4u);
  EXPECT_EQ(written[0].id, 0x180B9294u);
  EXPECT_EQ(written[0].data[4], 0x00);
  EXPECT_EQ(written[2].data[4], 0x01);
}

TEST_F(TestWiboticCanDriverNode, ChargerEnableFailsWithoutReply)
{
  can_->SetRespond(false);
  CreateNode(
    {rclcpp::Parameter("max_service_call_retries", 2),
     rclcpp::Parameter("service_call_timeout", 0.05)});
  const auto error = node_->SetChargerEnabled(true);
  ASSERT_TRUE(error);
  EXPECT_NE(error->find("2 attempts"), std::string::npos);
  EXPECT_EQ(can_->Written().size(), 4u);
}

TEST_F(TestWiboticCanDriverNode, ChargerEnableFailsWhenWriteFails)
{
  can_->SetFailWrites(true);
  CreateNode();
  const auto error = node_->SetChargerEnabled(true);
  ASSERT_TRUE(error);
  EXPECT_NE(error->find("CAN write failed"), std::string::npos);
}

TEST_F(TestWiboticCanDriverNode, ChargerEnableFailsWhenReceiverKeepsOtherValue)
{
  can_->SetReplyOpposite(true);
  CreateNode();
  const auto error = node_->SetChargerEnabled(true);
  ASSERT_TRUE(error);
  EXPECT_NE(error->find("ChargerEnable = 0"), std::string::npos);
}

TEST_F(TestWiboticCanDriverNode, EnablesChargerOnStartWhenAsked)
{
  CreateNode({rclcpp::Parameter("charger_enable_on_start", "enable")});
  const auto written = can_->Written();
  ASSERT_EQ(written.size(), 2u);
  EXPECT_EQ(written[0].data[4], 0x01);
}

TEST_F(TestWiboticCanDriverNode, RejectsUnknownStartMode)
{
  EXPECT_ANY_THROW(CreateNode({rclcpp::Parameter("charger_enable_on_start", "toggle")}));
}

}  // namespace
}  // namespace wibotic_connector_can

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
