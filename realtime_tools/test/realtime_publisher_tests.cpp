// Copyright (c) 2019, Open Source Robotics Foundation, Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Open Source Robotics Foundation, Inc. nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gmock/gmock.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/executors.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/utilities.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "test_msgs/msg/strings.hpp"

using StringMsg = test_msgs::msg::Strings;
using realtime_tools::RealtimePublisher;

struct StringCallback
{
  StringMsg msg_;
  std::mutex mtx_;

  void callback(const StringMsg::ConstSharedPtr msg)
  {
    std::unique_lock<std::mutex> lock(mtx_);
    msg_ = *msg;
  }
};

void verify_publisher(
  RealtimePublisher<StringMsg> & rt_pub, const std::shared_ptr<rclcpp::Node> & node,
  const rclcpp::QoS & qos, const std::string & topic)
{
  const char * expected_msg = "Hello World";
  ASSERT_TRUE(rt_pub.can_publish());

  StringMsg msg;
  msg.string_value = expected_msg;
  ASSERT_TRUE(rt_pub.try_publish(msg));

  // make sure subscriber gets it (created after publishing to verify transient_local latching)
  StringCallback str_callback;
  auto sub = node->create_subscription<StringMsg>(
    topic, qos, std::bind(&StringCallback::callback, &str_callback, std::placeholders::_1));

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);

  auto start_time = std::chrono::steady_clock::now();
  while (str_callback.msg_.string_value.empty() &&
         (std::chrono::steady_clock::now() - start_time) < std::chrono::seconds(2)) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  EXPECT_STREQ(expected_msg, str_callback.msg_.string_value.c_str());
}

TEST(RealtimePublisher, rt_can_try_publish)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("construct_move_destruct");
  rclcpp::QoS qos(10);
  qos.reliable().transient_local();

  RealtimePublisher<StringMsg> rt_pub(node, "~/rt_publish", qos);
  verify_publisher(rt_pub, node, qos, "~/rt_publish");

  rclcpp::shutdown();
}

TEST(RealtimePublisher, rt_can_try_publish_deprecated)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("construct_move_destruct_deprecated");
  rclcpp::QoS qos(10);
  qos.reliable().transient_local();
  auto pub = node->create_publisher<StringMsg>("~/rt_publish_dep", qos);

#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4996)
#endif
#if defined(__clang__) || defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
  RealtimePublisher<StringMsg> rt_pub(pub);
#if defined(__clang__) || defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
#ifdef _MSC_VER
#pragma warning(pop)
#endif

  verify_publisher(rt_pub, node, qos, "~/rt_publish_dep");

  rclcpp::shutdown();
}

namespace
{
struct RclcppGuard
{
  RclcppGuard() { rclcpp::init(0, nullptr); }
  ~RclcppGuard()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};
}  // namespace

TEST(RealtimePublisher, invalid_constructor_arguments_throw)
{
  RclcppGuard rclcpp_guard;
  auto node = std::make_shared<rclcpp::Node>("invalid_args_node");
  rclcpp::QoS qos(10);
  rclcpp::PublisherOptions options;
  StringMsg prototype;

  EXPECT_THROW(
    (RealtimePublisher<StringMsg>(node, "~/zero_q1", qos, std::size_t{0})), std::invalid_argument);
  EXPECT_THROW(
    (RealtimePublisher<StringMsg>(node, "~/zero_q2", qos, options, std::size_t{0})),
    std::invalid_argument);
  EXPECT_THROW(
    (RealtimePublisher<StringMsg>(node, "~/zero_q3", qos, std::size_t{0}, prototype)),
    std::invalid_argument);
  EXPECT_THROW(
    (RealtimePublisher<StringMsg>(node, "~/zero_q4", qos, options, std::size_t{0}, prototype)),
    std::invalid_argument);

  auto pub = node->create_publisher<StringMsg>("~/zero_q_dep", qos);
#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4996)
#endif
#if defined(__clang__) || defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
  EXPECT_THROW((RealtimePublisher<StringMsg>(pub, 0)), std::invalid_argument);
  EXPECT_THROW(
    (RealtimePublisher<StringMsg>(RealtimePublisher<StringMsg>::PublisherSharedPtr{})),
    std::invalid_argument);
#if defined(__clang__) || defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
#ifdef _MSC_VER
#pragma warning(pop)
#endif
}

TEST(RealtimePublisher, constructor_overloads_configure_queue_capacity)
{
  RclcppGuard rclcpp_guard;
  auto node = std::make_shared<rclcpp::Node>("ctor_overloads_node");
  rclcpp::QoS qos(10);
  rclcpp::PublisherOptions options;
  StringMsg prototype;
  prototype.string_value.assign(32, 'a');

  RealtimePublisher<StringMsg> default_pub(node, "~/ctor_default", qos);
  EXPECT_EQ(1u, default_pub.queue_capacity());

  RealtimePublisher<StringMsg> int_literal_pub(node, "~/ctor_int_literal", qos, 4);
  EXPECT_EQ(4u, int_literal_pub.queue_capacity());

  RealtimePublisher<StringMsg> opts_q_pub(node, "~/ctor_opts_q", qos, options, 5);
  EXPECT_EQ(5u, opts_q_pub.queue_capacity());

  RealtimePublisher<StringMsg> opts_proto_pub(
    node, "~/ctor_opts_proto", qos, options, 3, prototype);
  EXPECT_EQ(3u, opts_proto_pub.queue_capacity());
  ASSERT_TRUE(opts_proto_pub.try_publish([&](StringMsg & slot) {
    EXPECT_GE(slot.string_value.capacity(), prototype.string_value.capacity());
    slot.string_value.assign("ok");
  }));

  auto raw_pub = node->create_publisher<StringMsg>("~/ctor_dep_q", qos);
#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4996)
#endif
#if defined(__clang__) || defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
  RealtimePublisher<StringMsg> dep_q_pub(raw_pub, 6);
#if defined(__clang__) || defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
#ifdef _MSC_VER
#pragma warning(pop)
#endif
  EXPECT_EQ(6u, dep_q_pub.queue_capacity());
}

TEST(RealtimePublisher, burst_messages_are_queued_and_delivered_in_fifo_order)
{
  RclcppGuard rclcpp_guard;
  auto node = std::make_shared<rclcpp::Node>("burst_fifo_node");
  constexpr std::size_t kBurstSize = 16;
  rclcpp::QoS qos(kBurstSize + 4);
  qos.reliable().transient_local();

  std::vector<std::string> received;
  std::mutex received_mtx;
  auto sub =
    node->create_subscription<StringMsg>("~/burst_topic", qos, [&](const StringMsg::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(received_mtx);
      received.push_back(msg->string_value);
    });

  RealtimePublisher<StringMsg> rt_pub(node, "~/burst_topic", qos, kBurstSize);
  EXPECT_EQ(kBurstSize, rt_pub.queue_capacity());
  ASSERT_TRUE(rt_pub.can_publish());

  for (std::size_t i = 0; i < kBurstSize; ++i) {
    StringMsg msg;
    msg.string_value = "msg_" + std::to_string(i);
    EXPECT_TRUE(rt_pub.try_publish(msg)) << "Enqueue failed at index " << i;
  }

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    {
      std::lock_guard<std::mutex> lock(received_mtx);
      if (received.size() >= kBurstSize) {
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  std::lock_guard<std::mutex> lock(received_mtx);
  ASSERT_EQ(kBurstSize, received.size());
  for (std::size_t i = 0; i < kBurstSize; ++i) {
    EXPECT_EQ("msg_" + std::to_string(i), received[i]);
  }

  rt_pub.stop();
}

TEST(RealtimePublisher, in_place_try_publish_uses_preallocated_slots)
{
  RclcppGuard rclcpp_guard;
  auto node = std::make_shared<rclcpp::Node>("inplace_prealloc_node");
  constexpr std::size_t kQueueSize = 4;
  rclcpp::QoS qos(10);
  qos.reliable().transient_local();

  StringMsg prototype;
  prototype.string_value.assign(64, 'x');
  const std::size_t prototype_capacity = prototype.string_value.capacity();

  std::vector<std::string> received;
  std::mutex received_mtx;
  auto sub = node->create_subscription<StringMsg>(
    "~/inplace_topic", qos, [&](const StringMsg::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(received_mtx);
      received.push_back(msg->string_value);
    });

  RealtimePublisher<StringMsg> rt_pub(node, "~/inplace_topic", qos, kQueueSize, prototype);
  EXPECT_EQ(kQueueSize, rt_pub.queue_capacity());

  for (std::size_t i = 0; i < kQueueSize; ++i) {
    ASSERT_TRUE(rt_pub.try_publish([i, prototype_capacity](StringMsg & slot) {
      EXPECT_GE(slot.string_value.capacity(), prototype_capacity);
      slot.string_value.assign("inplace_" + std::to_string(i));
    }));
  }

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    {
      std::lock_guard<std::mutex> lock(received_mtx);
      if (received.size() >= kQueueSize) {
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  std::lock_guard<std::mutex> lock(received_mtx);
  ASSERT_EQ(kQueueSize, received.size());
  for (std::size_t i = 0; i < kQueueSize; ++i) {
    EXPECT_EQ("inplace_" + std::to_string(i), received[i]);
  }

  rt_pub.stop();
}

TEST(RealtimePublisher, stop_disables_publishing_and_is_idempotent)
{
  RclcppGuard rclcpp_guard;
  auto node = std::make_shared<rclcpp::Node>("stop_idempotent_node");
  rclcpp::QoS qos(10);

  RealtimePublisher<StringMsg> rt_pub(node, "~/stop_topic", qos, std::size_t{4});
  EXPECT_EQ(4u, rt_pub.queue_capacity());
  EXPECT_TRUE(rt_pub.can_publish());

  rt_pub.stop();
  rt_pub.stop();

  EXPECT_FALSE(rt_pub.can_publish());
  StringMsg msg;
  msg.string_value = "after_stop";
  EXPECT_FALSE(rt_pub.try_publish(msg));
  EXPECT_FALSE(rt_pub.try_publish([](StringMsg & slot) { slot.string_value = "after_stop"; }));
}

TEST(RealtimePublisher, multi_message_fifo_delivery_and_concurrent_producers)
{
  RclcppGuard rclcpp_guard;
  auto node = std::make_shared<rclcpp::Node>("stress_node");
  constexpr std::size_t kTotalMessages = 100;
  rclcpp::QoS qos(kTotalMessages + 20);
  qos.reliable().transient_local();

  std::vector<std::string> received;
  std::mutex received_mtx;
  auto sub = node->create_subscription<StringMsg>(
    "~/stress_topic", qos, [&](const StringMsg::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(received_mtx);
      received.push_back(msg->string_value);
    });

  RealtimePublisher<StringMsg> rt_pub(node, "~/stress_topic", qos, std::size_t{8});

  // Sequential single-producer FIFO check across queue wrap-arounds.
  for (std::size_t i = 0; i < kTotalMessages; ++i) {
    StringMsg msg;
    msg.string_value = "seq_" + std::to_string(i);
    while (!rt_pub.try_publish(msg)) {
      std::this_thread::yield();
    }
  }

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    {
      std::lock_guard<std::mutex> lock(received_mtx);
      if (received.size() >= kTotalMessages) {
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  {
    std::lock_guard<std::mutex> lock(received_mtx);
    ASSERT_EQ(kTotalMessages, received.size());
    for (std::size_t i = 0; i < kTotalMessages; ++i) {
      EXPECT_EQ("seq_" + std::to_string(i), received[i]);
    }
  }

  // Concurrent try_publish calls must remain race-free without corrupting the queue.
  constexpr int kProducers = 4;
  constexpr int kPerProducer = 25;
  std::atomic<std::size_t> accepted{0};
  std::vector<std::thread> producers;
  for (int t = 0; t < kProducers; ++t) {
    producers.emplace_back([&, t]() {
      for (int i = 0; i < kPerProducer; ++i) {
        StringMsg msg;
        msg.string_value = "t" + std::to_string(t) + "_" + std::to_string(i);
        if (rt_pub.try_publish(msg)) {
          accepted.fetch_add(1, std::memory_order_relaxed);
        }
        std::this_thread::yield();
      }
    });
  }
  for (auto & th : producers) {
    th.join();
  }

  const std::size_t expected_total = kTotalMessages + accepted.load();
  const auto deadline2 = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline2) {
    exec.spin_some();
    {
      std::lock_guard<std::mutex> lock(received_mtx);
      if (received.size() >= expected_total) {
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  std::lock_guard<std::mutex> lock(received_mtx);
  EXPECT_EQ(expected_total, received.size());
  std::set<std::string> unique_concurrent(
    received.begin() + static_cast<std::ptrdiff_t>(kTotalMessages), received.end());
  EXPECT_EQ(accepted.load(), unique_concurrent.size());

  rt_pub.stop();
}
