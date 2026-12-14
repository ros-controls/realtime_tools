// Copyright (c) 2025, Brian Jin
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

// Author: Brian Jin

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>

#include <test_msgs/msg/empty.hpp>

#include "rclcpp/node.hpp"

#include <realtime_tools/realtime_publisher.hpp>
#include <realtime_tools/utils/publisher_interface.hpp>

using EmptyMsg = test_msgs::msg::Empty;

template <std::size_t QueueCapacity>
using QueuedPublisher = realtime_tools::RealtimePublisher<EmptyMsg, QueueCapacity>;

class MockPublisher : public realtime_tools::utils::PublisherInterface<EmptyMsg>
{
public:
  MOCK_METHOD(void, publish, (const EmptyMsg & msg), (override));
};

class PublishTest : public ::testing::TestWithParam<int>
{
};

TEST_P(PublishTest, PushAndPublish)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  EmptyMsg msg;

  const int expected_publish_calls = GetParam();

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

  QueuedPublisher<1> rt_pub(mock_publisher_ptr);

  for (int i = 0; i < expected_publish_calls; ++i) {
    ASSERT_TRUE(rt_pub.try_publish(msg));
    // The predicate handles a publish that happens before we start waiting.
    std::unique_lock<std::mutex> lock(mtx);
    publish_cv.wait(lock, [&publish_count, i]() { return publish_count > i; });
  }

  std::cout << "All expected publish calls received: " << publish_count << std::endl;
}

INSTANTIATE_TEST_SUITE_P(RealtimePublisherQueueModeTests, PublishTest, ::testing::Values(1, 5, 10));

TEST(RealtimePublisherQueueModeTests, PushCapacity)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  EmptyMsg msg;

  static constexpr int kExpectedPublishCalls = 7;

  // Synchronization primitives to wait for publish call
  std::mutex mtx;
  std::condition_variable test_cv;
  int publish_count{0};

  EXPECT_CALL(*mock_publisher_ptr, publish(testing::Eq(msg)))
    .Times(testing::Exactly(kExpectedPublishCalls))
    .WillRepeatedly(testing::InvokeWithoutArgs([&]() {
      std::unique_lock<std::mutex> lock(mtx);
      publish_count++;
      if (publish_count >= kExpectedPublishCalls) {
        test_cv.notify_one();
      }
    }));

  QueuedPublisher<kExpectedPublishCalls> rt_pub(mock_publisher_ptr);

  for (int i = 0; i < kExpectedPublishCalls; ++i) {
    ASSERT_TRUE(rt_pub.try_publish(msg));
  }

  // block until called
  {
    std::unique_lock<std::mutex> lock(mtx);
    test_cv.wait(lock, [&publish_count]() { return publish_count >= kExpectedPublishCalls; });
  }

  std::cout << "All expected publish calls received: " << publish_count << std::endl;
}

TEST(RealtimePublisherQueueModeTests, Constructor)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  QueuedPublisher<2> rt_pub(mock_publisher_ptr);

  // The publishing thread starts on construction
  EXPECT_TRUE(rt_pub.get_thread().joinable());
  EXPECT_TRUE(rt_pub.can_publish());
}

TEST(RealtimePublisherQueueModeTests, FullQueueRejectsMessages)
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
    QueuedPublisher<kCapacity> rt_pub(mock_publisher_ptr);
    ASSERT_TRUE(rt_pub.try_publish(msg));
    {
      std::unique_lock<std::mutex> lock(mtx);
      cv.wait(lock, [&publishing]() { return publishing; });
    }
    for (std::size_t i = 0; i < kCapacity; ++i) {
      ASSERT_TRUE(rt_pub.can_publish());
      ASSERT_TRUE(rt_pub.try_publish(msg));
    }
    EXPECT_FALSE(rt_pub.can_publish());
    EXPECT_FALSE(rt_pub.try_publish(msg));

    // Messages still queued after stop() are discarded, so publish is only called once.
    rt_pub.stop();
    {
      std::lock_guard<std::mutex> lock(mtx);
      release = true;
    }
    cv.notify_all();
  }
}

TEST(RealtimePublisherQueueModeTests, PublishExceptionDoesNotStopThread)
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

  QueuedPublisher<2> rt_pub(mock_publisher_ptr);
  ASSERT_TRUE(rt_pub.try_publish(msg));
  ASSERT_TRUE(rt_pub.try_publish(msg));

  std::unique_lock<std::mutex> lock(mtx);
  EXPECT_TRUE(
    test_cv.wait_for(lock, std::chrono::seconds(5), [&published]() { return published; }));
}

TEST(RealtimePublisherQueueModeTests, Stop)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  QueuedPublisher<2> rt_pub(mock_publisher_ptr);

  rt_pub.stop();
  // Subsequent calls should have no effect
  rt_pub.stop();
}

TEST(RealtimePublisherQueueModeTests, SleepPollDurationDelaysPublish)
{
  using namespace std::chrono_literals;
  constexpr auto kPoll = 200ms;
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();

  std::mutex mtx;
  std::condition_variable publish_cv;
  bool published{false};
  EXPECT_CALL(*mock_publisher_ptr, publish(testing::_))
    .Times(1)
    .WillOnce(testing::InvokeWithoutArgs([&]() {
      std::lock_guard<std::mutex> lock(mtx);
      published = true;
      publish_cv.notify_one();
    }));

  // The publishing thread starts sleeping on the empty queue before the constructor returns.
  QueuedPublisher<2> rt_pub(mock_publisher_ptr, kPoll);
  const auto start = std::chrono::steady_clock::now();
  ASSERT_TRUE(rt_pub.try_publish(EmptyMsg()));

  std::unique_lock<std::mutex> lock(mtx);
  ASSERT_TRUE(publish_cv.wait_for(lock, 10 * kPoll, [&published]() { return published; }));
  EXPECT_GE(std::chrono::steady_clock::now() - start, kPoll / 2);
}

TEST(RealtimePublisherQueueModeTests, ROSPublisher)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("queue_mode_publisher");
  rclcpp::QoS qos(10);
  qos.reliable().transient_local();
  QueuedPublisher<2> rt_pub(node, "~/rt_publish", qos);

  EXPECT_TRUE(rt_pub.get_thread().joinable());
  EXPECT_TRUE(rt_pub.try_publish(EmptyMsg()));

  QueuedPublisher<2> rt_pub_with_poll(
    node, "~/rt_publish_poll", qos, rclcpp::PublisherOptions(), std::chrono::microseconds(10));
  EXPECT_TRUE(rt_pub_with_poll.try_publish(EmptyMsg()));

  rclcpp::shutdown();
}
