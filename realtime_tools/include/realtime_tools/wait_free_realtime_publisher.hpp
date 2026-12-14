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

#ifndef REALTIME_TOOLS__WAIT_FREE_REALTIME_PUBLISHER_HPP_
#define REALTIME_TOOLS__WAIT_FREE_REALTIME_PUBLISHER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/logging.hpp"
#include "rclcpp/publisher.hpp"
#include "realtime_tools/lock_free_queue.hpp"
#include "realtime_tools/realtime_helpers.hpp"
#include "realtime_tools/utils/publisher_interface.hpp"

namespace realtime_tools
{

template <class MessageT, std::size_t Capacity = 2>
class WaitFreeRealtimePublisher
/**
 * @brief A wait-free realtime-safe publisher using a lock-free queue
 *
 * This class provides a mechanism to publish ROS messages from a realtime context
 * without blocking or using locks. Messages are pushed to a lock-free single-producer
 * single-consumer (SPSC) queue from the realtime thread, and a separate non-realtime
 * thread handles the actual publishing operation.
 *
 * Messages are copy-assigned into a fixed buffer of slots that is reused, so once each slot has
 * held a message of the current size, pushing does not allocate.
 *
 * The publishing thread polls for new messages, sleeping for a configurable duration when there
 * are none. Shorter sleeps lower latency but use more CPU; see
 * benchmark/realtime_publishers_benchmark.cpp to measure the tradeoff.
 *
 * @tparam MessageT The ROS message type to publish
 * @tparam Capacity Number of messages that can wait while another one is being published
 *
 * Example usage:
 * @code
 *   auto ros_pub = node->create_publisher<std_msgs::msg::String>("topic", 10);
 *   WaitFreeRealtimePublisher<std_msgs::msg::String> rt_pub(ros_pub);
 *   rt_pub.start();  // Start the publishing thread
 *
 *   // From realtime context:
 *   std_msgs::msg::String msg;
 *   msg.data = "Hello";
 *   rt_pub.push(msg);  // Wait-free operation
 * @endcode
 */
{
  static_assert(Capacity > 0, "Capacity must be at least 1");

public:
  using PublisherSharedPtr = typename rclcpp::Publisher<MessageT>::SharedPtr;

  /// Default sleep_poll_duration for the constructors.
  static constexpr std::chrono::microseconds kDefaultSleepPollDuration{1};

  /**
   * @brief Constructor that wraps a ROS publisher
   *
   * Creates a wait-free realtime publisher by wrapping a standard ROS publisher.
   * The publishing thread is not started automatically; call start() to begin publishing.
   *
   * @param publisher The ROS publisher to wrap for realtime-safe publishing
   * @param sleep_poll_duration How long the publishing thread sleeps when there is nothing to
   *                            publish. Lower values reduce latency but increase CPU usage.
   */
  explicit WaitFreeRealtimePublisher(
    PublisherSharedPtr publisher,
    std::chrono::nanoseconds sleep_poll_duration = kDefaultSleepPollDuration)
  : WaitFreeRealtimePublisher(
      std::make_shared<utils::ROSPublisherWrapper<MessageT>>(publisher), sleep_poll_duration)
  {
  }

  /**
   * @brief Constructor that accepts a custom publisher interface
   *
   * Creates a wait-free realtime publisher using a custom publisher implementation.
   * Useful for testing or alternative publishing implementations.
   * The publishing thread is not started automatically; call start() to begin publishing.
   *
   * @param publisher A shared pointer to a publisher interface implementation
   * @param sleep_poll_duration How long the publishing thread sleeps when there is nothing to
   *                            publish
   */
  explicit WaitFreeRealtimePublisher(
    std::shared_ptr<utils::PublisherInterface<MessageT>> publisher,
    std::chrono::nanoseconds sleep_poll_duration = kDefaultSleepPollDuration)
  : publisher_(publisher), sleep_poll_duration_(sleep_poll_duration)
  {
    for (std::size_t i = 0; i < kNumSlots; ++i) {
      // Cannot fail: the queue holds every slot.
      static_cast<void>(available_slots_.push(i));
    }
  }

  /**
   * @brief Destructor
   *
   * Automatically stops the publishing thread and waits for it to complete.
   */
  ~WaitFreeRealtimePublisher() { stop(); }

  /**
   * @brief Stop the publishing thread
   *
   * Signals the publishing thread to exit and waits for it to complete. Messages that have not
   * been published yet are discarded. This method is idempotent and can be called multiple
   * times safely. It is automatically called by the destructor.
   */
  void stop()
  {
    is_running_ = false;
    if (thread_.joinable()) {
      thread_.join();
    }

    std::size_t slot;
    while (pending_slots_.pop(slot)) {
      // Cannot fail: the queue holds every slot.
      static_cast<void>(available_slots_.push(slot));
    }
  }

  /**
   * @brief Start the publishing thread with realtime scheduling and CPU affinity
   *
   * @param thread_priority SCHED_FIFO priority (1-99); 0 or less keeps the default scheduling
   * @param cpu_affinity CPU core IDs to pin the thread to; empty for no pinning
   * @throws std::runtime_error If the settings cannot be applied, e.g. without realtime
   *         privileges or on platforms that do not support them
   */
  void start(int thread_priority, const std::vector<int> & cpu_affinity)
  {
    auto result = start_(thread_priority, cpu_affinity);

    if (!result.first) {
      throw std::runtime_error(result.second);
    }
  }

  /**
   * @brief Start the publishing thread with default settings
   *
   * Starts the publishing thread without realtime scheduling or CPU affinity.
   * The thread will run with the default scheduling policy of the system.
   *
   * @throws std::runtime_error If the thread fails to start
   */
  void start()
  {
    auto result = start_(-1, {});

    if (!result.first) {
      throw std::runtime_error(
        "Failed to start WaitFreeRealtimePublisher thread: " + result.second);
    }
  }

  /**
   * @brief Push a message to the publishing queue (wait-free operation)
   *
   * Does not block or take locks. Copying the message only allocates if it is larger than any
   * message previously stored in the slot. If the queue is full, the message is dropped and the
   * method returns false.
   * WARNING: This method is not threadsafe if called in multiple threads.
   *
   * @param msg The message to publish
   * @return true if the message was successfully queued, false if the queue was full
   */
  bool push(const MessageT & msg)
  {
    std::size_t slot;
    if (!available_slots_.pop(slot)) {
      return false;
    }
    msg_buffer_[slot] = msg;
    return pending_slots_.push(slot);
  }

  /**
   * @brief Check if the publishing thread is running
   *
   * @return true if the publishing thread is active, false otherwise
   */
  bool running() const { return is_running_; }

private:
  /**
   * @brief Internal method to start the publishing thread with optional realtime settings
   *
   * See start(int, const std::vector<int> &) for the parameters.
   *
   * @return A pair containing success status and a descriptive message
   */
  std::pair<bool, std::string> start_(int thread_priority, const std::vector<int> & cpu_affinity)
  {
    if (!thread_.joinable()) {
      is_running_ = true;

      // The publishing thread applies its own settings before it starts publishing, and
      // reports back whether they succeeded.
      std::promise<std::pair<bool, std::string>> settings_promise;
      auto settings_result = settings_promise.get_future();

      thread_ = std::thread([this, thread_priority, cpu_affinity,
                             settings_promise = std::move(settings_promise)]() mutable {
        if (!cpu_affinity.empty()) {
          auto affinity_result = set_current_thread_affinity(cpu_affinity);
          if (!affinity_result.first) {
            settings_promise.set_value(affinity_result);
            return;
          }
        }
        if (thread_priority > 0 && !configure_sched_fifo(thread_priority)) {
          settings_promise.set_value(
            {false, "Failed to set SCHED_FIFO with priority " + std::to_string(thread_priority)});
          return;
        }
        settings_promise.set_value({true, "Thread started."});
        publishing_loop();
      });

      auto result = settings_result.get();
      if (!result.first) {
        stop();
      }
      return result;
    }

    return {true, "Thread is already running."};
  }

  /**
   * @brief The main publishing loop executed by the background thread
   *
   * Publishes pending slots in order and makes them available to the producer again. When none
   * are pending, it sleeps for the configured duration to avoid busy-waiting.
   */
  void publishing_loop()
  {
    std::size_t slot;
    while (is_running_) {
      if (!pending_slots_.pop(slot)) {
        std::this_thread::sleep_for(sleep_poll_duration_);
        continue;
      }

      try {
        publisher_->publish(msg_buffer_.at(slot));
      } catch (const std::exception & e) {
        RCLCPP_ERROR(
          rclcpp::get_logger("WaitFreeRealtimePublisher"), "Failed to publish message: %s",
          e.what());
      }
      // Cannot fail: the queue holds every slot.
      static_cast<void>(available_slots_.push(slot));
    }
  }

  /// Capacity queued messages plus the one being published
  static constexpr std::size_t kNumSlots = Capacity + 1;

  /// Message storage, reused so that copies into it do not reallocate
  std::array<MessageT, kNumSlots> msg_buffer_;

  /// Indices into msg_buffer_ the producer may write (consumer -> producer)
  LockFreeSPSCQueue<std::size_t, kNumSlots> available_slots_;

  /// Indices into msg_buffer_ waiting to be published, in push order (producer -> consumer)
  LockFreeSPSCQueue<std::size_t, kNumSlots> pending_slots_;

  /// Publisher interface used to publish messages
  std::shared_ptr<utils::PublisherInterface<MessageT>> publisher_;

  /// Atomic flag indicating whether the publishing thread is running
  std::atomic<bool> is_running_{false};

  /// Duration to sleep when the queue is empty (configurable to balance CPU usage vs latency)
  const std::chrono::nanoseconds sleep_poll_duration_;

  /// Background thread that handles message publishing
  std::thread thread_;
};

}  // namespace realtime_tools
#endif  // REALTIME_TOOLS__WAIT_FREE_REALTIME_PUBLISHER_HPP_
