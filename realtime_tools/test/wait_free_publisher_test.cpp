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
#include <vector>

#include <test_msgs/msg/empty.hpp>

#include "rclcpp/node.hpp"

#include <realtime_tools/utils/publisher_interface.hpp>
#include <realtime_tools/wait_free_realtime_publisher.hpp>

class MockPublisher : public realtime_tools::utils::PublisherInterface<test_msgs::msg::Empty>
{
public:
  MOCK_METHOD(void, publish, (const test_msgs::msg::Empty & msg), (override));
};

class PublishTest : public ::testing::TestWithParam<int>
{
};

TEST_P(PublishTest, PushAndPublish)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  test_msgs::msg::Empty msg;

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

  realtime_tools::WaitFreeRealtimePublisher<test_msgs::msg::Empty, 1> rt_pub(mock_publisher_ptr);
  rt_pub.start();

  for (int i = 0; i < expected_publish_calls; ++i) {
    ASSERT_TRUE(rt_pub.push(msg));
    // The predicate handles a publish that happens before we start waiting.
    std::unique_lock<std::mutex> lock(mtx);
    publish_cv.wait(lock, [&publish_count, i]() { return publish_count > i; });
  }

  std::cout << "All expected publish calls received: " << publish_count << std::endl;

  rt_pub.stop();
}

INSTANTIATE_TEST_SUITE_P(WaitFreeRealtimePublisherTests, PublishTest, ::testing::Values(1, 5, 10));

TEST(WaitFreeRealtimePublisherTests, PushCapacity)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  test_msgs::msg::Empty msg;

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

  realtime_tools::WaitFreeRealtimePublisher<test_msgs::msg::Empty, kExpectedPublishCalls> rt_pub(
    mock_publisher_ptr);
  rt_pub.start();

  for (int i = 0; i < kExpectedPublishCalls; ++i) {
    ASSERT_TRUE(rt_pub.push(msg));
  }

  // block until called
  {
    std::unique_lock<std::mutex> lock(mtx);
    test_cv.wait(lock, [&publish_count]() { return publish_count >= kExpectedPublishCalls; });
  }

  std::cout << "All expected publish calls received: " << publish_count << std::endl;

  rt_pub.stop();
}

TEST(WaitFreeRealtimePublisherTests, Constructor)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  realtime_tools::WaitFreeRealtimePublisher<test_msgs::msg::Empty> rt_pub(mock_publisher_ptr);

  // Should not be running after construction
  EXPECT_FALSE(rt_pub.running());
}

TEST(WaitFreeRealtimePublisherTests, Destructor)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  realtime_tools::WaitFreeRealtimePublisher<test_msgs::msg::Empty> rt_pub(mock_publisher_ptr);
  // Should destruct without blocking
}

TEST(WaitFreeRealtimePublisherTests, Start)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  realtime_tools::WaitFreeRealtimePublisher<test_msgs::msg::Empty> rt_pub(mock_publisher_ptr);

  // Call once
  rt_pub.start();
  EXPECT_TRUE(rt_pub.running());

  // Subsequent calls should have no effect
  rt_pub.start();
  EXPECT_TRUE(rt_pub.running());
}

// Needs realtime privileges, so it is only compiled.
TEST(DISABLED_WaitFreeRealtimePublisherTests, RealtimeStart)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  realtime_tools::WaitFreeRealtimePublisher<test_msgs::msg::Empty> rt_pub(mock_publisher_ptr);

  int thread_priority = 10;
  std::vector<int> cpu_affinity = {0};

  // Call once
  rt_pub.start(thread_priority, cpu_affinity);
}

TEST(WaitFreeRealtimePublisherTests, StopDiscardsPendingMessages)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  EXPECT_CALL(*mock_publisher_ptr, publish(testing::_)).Times(0);
  realtime_tools::WaitFreeRealtimePublisher<test_msgs::msg::Empty> rt_pub(mock_publisher_ptr);
  test_msgs::msg::Empty msg;

  // Not started, so nothing is published and the queue fills up.
  int accepted = 0;
  while (rt_pub.push(msg)) {
    ++accepted;
  }
  ASSERT_GT(accepted, 0);

  rt_pub.stop();

  int accepted_after_stop = 0;
  while (rt_pub.push(msg)) {
    ++accepted_after_stop;
  }
  EXPECT_EQ(accepted_after_stop, accepted);
}

TEST(WaitFreeRealtimePublisherTests, PublishExceptionDoesNotStopThread)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  test_msgs::msg::Empty msg;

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

  realtime_tools::WaitFreeRealtimePublisher<test_msgs::msg::Empty> rt_pub(mock_publisher_ptr);
  rt_pub.start();
  ASSERT_TRUE(rt_pub.push(msg));
  ASSERT_TRUE(rt_pub.push(msg));

  std::unique_lock<std::mutex> lock(mtx);
  EXPECT_TRUE(
    test_cv.wait_for(lock, std::chrono::seconds(5), [&published]() { return published; }));
}

TEST(WaitFreeRealtimePublisherTests, Stop)
{
  auto mock_publisher_ptr = std::make_shared<MockPublisher>();
  realtime_tools::WaitFreeRealtimePublisher<test_msgs::msg::Empty> rt_pub(mock_publisher_ptr);

  // Empty call should be ok
  rt_pub.stop();
  EXPECT_FALSE(rt_pub.running());

  // Call once
  rt_pub.start();

  // Regular stop should also be ok
  rt_pub.stop();
  EXPECT_FALSE(rt_pub.running());

  // Subsequent calls should have no effect
  rt_pub.stop();
  EXPECT_FALSE(rt_pub.running());
}

TEST(WaitFreeRealtimePublisherTests, ROSPublisher)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("construct_move_destruct");
  rclcpp::QoS qos(10);
  qos.reliable().transient_local();
  auto pub = node->create_publisher<test_msgs::msg::Empty>("~/rt_publish", qos);
  realtime_tools::WaitFreeRealtimePublisher<test_msgs::msg::Empty> rt_pub(pub);

  rt_pub.start();
  EXPECT_TRUE(rt_pub.running());

  rclcpp::shutdown();
}
