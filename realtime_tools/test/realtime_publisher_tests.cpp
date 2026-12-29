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

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include "rclcpp/executors.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/utilities.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "test_msgs/msg/empty.hpp"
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

template <std::size_t QueueCapacity>
void verify_publisher(
  RealtimePublisher<StringMsg, QueueCapacity> & rt_pub, const std::shared_ptr<rclcpp::Node> & node,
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

using EmptyMsg = test_msgs::msg::Empty;

class MockPublisher
{
public:
  MOCK_METHOD(void, publish, (const EmptyMsg & msg));
};

template <std::size_t QueueCapacity>
using WaitFreePublisher =
  realtime_tools::detail::RealtimePublisherImpl<EmptyMsg, QueueCapacity, MockPublisher>;

TEST(RealtimePublisherWaitFreeTests, PublishRecyclesSlots)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  EmptyMsg msg;

  // More messages than slots, so slots must be reused
  constexpr int expected_publish_calls = 10;

  // Synchronization primitives to wait for publish call
  std::mutex mtx;
  std::condition_variable publish_cv;
  int publish_count{0};

  EXPECT_CALL(*mock_publisher_ptr, publish(testing::Eq(msg)))
    .Times(testing::Exactly(expected_publish_calls))
    .WillRepeatedly(testing::InvokeWithoutArgs([&]() {
      std::lock_guard<std::mutex> lock(mtx);
      publish_count++;
      publish_cv.notify_one();
    }));

  WaitFreePublisher<1> rt_pub(mock_publisher_ptr);

  for (int i = 0; i < expected_publish_calls; ++i) {
    ASSERT_TRUE(rt_pub.try_publish(msg));
    // The predicate handles a publish that happens before we start waiting.
    std::unique_lock<std::mutex> lock(mtx);
    ASSERT_TRUE(publish_cv.wait_for(
      lock, std::chrono::seconds(5), [&publish_count, i]() { return publish_count > i; }));
  }
}

// Sets release and notifies on destruction, so a publish callback blocked on it always returns
// and the publisher's destructor can join its thread, even after a failed assertion.
struct ReleaseGuard
{
  std::mutex & mtx_;
  std::condition_variable & cv_;
  bool & release_;

  ~ReleaseGuard()
  {
    {
      std::lock_guard<std::mutex> lock(mtx_);
      release_ = true;
    }
    cv_.notify_all();
  }
};

TEST(RealtimePublisherWaitFreeTests, FullQueueRejectsMessages)
{
  static constexpr std::size_t kCapacity = 2;
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  EmptyMsg msg;

  // The first publish blocks until released, so later messages stay queued.
  std::mutex mtx;
  std::condition_variable cv;
  bool publishing = false;
  bool release = false;
  EXPECT_CALL(*mock_publisher_ptr, publish(testing::_))
    .Times(1)
    .WillOnce(testing::InvokeWithoutArgs([&]() {
      std::unique_lock<std::mutex> lock(mtx);
      publishing = true;
      cv.notify_all();
      cv.wait(lock, [&release]() { return release; });
    }));

  {
    WaitFreePublisher<kCapacity> rt_pub(mock_publisher_ptr);
    // Declared after rt_pub so it is destroyed first.
    const ReleaseGuard release_guard{mtx, cv, release};
    ASSERT_TRUE(rt_pub.try_publish(msg));
    {
      std::unique_lock<std::mutex> lock(mtx);
      ASSERT_TRUE(
        cv.wait_for(lock, std::chrono::seconds(5), [&publishing]() { return publishing; }));
    }
    for (std::size_t i = 0; i < kCapacity; ++i) {
      ASSERT_TRUE(rt_pub.can_publish());
      ASSERT_TRUE(rt_pub.try_publish(msg));
    }
    EXPECT_FALSE(rt_pub.can_publish());
    EXPECT_FALSE(rt_pub.try_publish(msg));

    // Messages still queued after stop() are discarded, so publish is only called once.
    rt_pub.stop();
  }
}

TEST(RealtimePublisherWaitFreeTests, PublishExceptionDoesNotStopThread)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  EmptyMsg msg;

  std::mutex mtx;
  std::condition_variable test_cv;
  bool published = false;

  EXPECT_CALL(*mock_publisher_ptr, publish(testing::_))
    .WillOnce(testing::Throw(std::runtime_error("publish failed")))
    .WillOnce(testing::InvokeWithoutArgs([&]() {
      std::lock_guard<std::mutex> lock(mtx);
      published = true;
      test_cv.notify_one();
    }));

  WaitFreePublisher<2> rt_pub(mock_publisher_ptr);
  ASSERT_TRUE(rt_pub.try_publish(msg));
  ASSERT_TRUE(rt_pub.try_publish(msg));

  std::unique_lock<std::mutex> lock(mtx);
  EXPECT_TRUE(
    test_cv.wait_for(lock, std::chrono::seconds(5), [&published]() { return published; }));
}

TEST(RealtimePublisherWaitFreeTests, rt_can_try_publish)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("construct_move_destruct_wait_free");
  rclcpp::QoS qos(10);
  qos.reliable().transient_local();

  RealtimePublisher<StringMsg, 2> rt_pub(node, "~/rt_publish_wait_free", qos);
  verify_publisher(rt_pub, node, qos, "~/rt_publish_wait_free");

  RealtimePublisher<StringMsg, 2> rt_pub_with_poll(
    node, "~/rt_publish_wait_free_poll", qos, rclcpp::PublisherOptions(),
    std::chrono::microseconds(10));
  verify_publisher(rt_pub_with_poll, node, qos, "~/rt_publish_wait_free_poll");

  rclcpp::shutdown();
}

// Message whose copy assignment throws on request, to simulate an allocation failure.
struct ThrowingCopyMsg
{
  bool throw_on_copy = false;

  ThrowingCopyMsg() = default;
  ThrowingCopyMsg(const ThrowingCopyMsg &) = default;
  ThrowingCopyMsg & operator=(const ThrowingCopyMsg & other)
  {
    if (other.throw_on_copy) {
      throw std::runtime_error("copy failed");
    }
    throw_on_copy = other.throw_on_copy;
    return *this;
  }
};

class ThrowingCopyMockPublisher
{
public:
  MOCK_METHOD(void, publish, (const ThrowingCopyMsg & msg));
};

TEST(RealtimePublisherWaitFreeTests, ThrowingCopyDoesNotLeakSlots)
{
  auto mock_publisher_ptr = std::make_shared<ThrowingCopyMockPublisher>();

  std::mutex mtx;
  std::condition_variable test_cv;
  bool published = false;
  EXPECT_CALL(*mock_publisher_ptr, publish(testing::_))
    .Times(1)
    .WillOnce(testing::InvokeWithoutArgs([&]() {
      std::lock_guard<std::mutex> lock(mtx);
      published = true;
      test_cv.notify_one();
    }));

  realtime_tools::detail::RealtimePublisherImpl<ThrowingCopyMsg, 1, ThrowingCopyMockPublisher>
    rt_pub(mock_publisher_ptr);

  // More failed copies than slots, so leaked slots would exhaust the publisher.
  ThrowingCopyMsg bad;
  bad.throw_on_copy = true;
  for (int i = 0; i < 3; ++i) {
    EXPECT_THROW(rt_pub.try_publish(bad), std::runtime_error);
    EXPECT_TRUE(rt_pub.can_publish());
  }

  ASSERT_TRUE(rt_pub.try_publish(ThrowingCopyMsg{}));
  std::unique_lock<std::mutex> lock(mtx);
  EXPECT_TRUE(
    test_cv.wait_for(lock, std::chrono::seconds(5), [&published]() { return published; }));
}
