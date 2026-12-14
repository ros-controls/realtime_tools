// Copyright (c) 2008, Willow Garage, Inc.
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
//    * Neither the name of the Willow Garage, Inc. nor the names of its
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

/*
 * Publishing ROS messages is difficult, as the publish function is
 * not realtime safe.  This class provides the proper locking so that
 * you can call publish in realtime and a separate (non-realtime)
 * thread will ensure that the message gets published over ROS.
 *
 * With a QueueCapacity > 0, the realtime side is wait-free instead: messages go through
 * lock-free queues and the publishing thread polls for them.
 *
 * Author: Stuart Glaser
 */
#ifndef REALTIME_TOOLS__REALTIME_PUBLISHER_HPP_
#define REALTIME_TOOLS__REALTIME_PUBLISHER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>

#include "rclcpp/create_publisher.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/publisher.hpp"
#include "realtime_tools/lock_free_queue.hpp"
#include "realtime_tools/utils/publisher_interface.hpp"

namespace realtime_tools
{
/**
 * \brief Publishes ROS messages from a realtime thread via a separate non-realtime thread.
 *
 * \tparam MessageT the ROS message type to publish
 * \tparam QueueCapacity 0 (default) hands messages over through a single slot guarded by a
 * mutex and wakes the publishing thread with a condition variable. A value > 0 selects the
 * wait-free queue mode: try_publish() copies into one of QueueCapacity + 1 reused slots
 * without locks or syscalls, and the publishing thread polls for messages, sleeping for a
 * duration fixed at construction. Up to QueueCapacity messages can wait while another one is
 * being published.
 */
template <class MessageT, std::size_t QueueCapacity = 0>
class RealtimePublisher
{
  static constexpr bool kQueueMode = QueueCapacity > 0;

public:
  /// Provide various typedefs to resemble the rclcpp::Publisher type
  using PublisherType = rclcpp::Publisher<MessageT>;
  using PublisherSharedPtr = typename rclcpp::Publisher<MessageT>::SharedPtr;

  using PublishedType = typename rclcpp::TypeAdapter<MessageT>::custom_type;
  using ROSMessageType = typename rclcpp::TypeAdapter<MessageT>::ros_message_type;

  RCLCPP_SMART_PTR_DEFINITIONS(RealtimePublisher)

  /// Default queue-mode poll sleep, about Linux's default timer slack.
  static constexpr std::chrono::microseconds kDefaultSleepPollDuration{50};

  /**
   * \brief Constructor for the realtime publisher that creates the publisher internally
   *
   * Starts a dedicated thread for message publishing.
   * The publishing thread runs the publishingLoop() function to handle message
   * delivery in a non-realtime context.
   *
   * \param node the node (or node interface/pointer) to create the publisher for
   * \param topic_name the topic name on which we want to publish
   * \param qos the QoS settings for the publisher
   * \param options the publisher options
   */
  template <typename NodeT>
  explicit RealtimePublisher(
    NodeT && node, const std::string & topic_name, const rclcpp::QoS & qos,
    const rclcpp::PublisherOptions & options = rclcpp::PublisherOptions())
  {
    initialize([&]() {
      return rclcpp::create_publisher<MessageT>(
        std::forward<NodeT>(node), topic_name, qos, options);
    });
  }

  /**
   * \brief Queue-mode constructor that creates the publisher internally and sets the poll sleep
   *
   * \param sleep_poll_duration how long the publishing thread sleeps when no message is queued
   *
   * See the constructor without sleep_poll_duration for the other parameters. Shorter sleeps
   * lower delivery latency but use more CPU. Linux extends sleeps of SCHED_OTHER threads by up
   * to ~50 us (timer slack), but not those of SCHED_FIFO threads, so very short sleeps cost much
   * more CPU when the publishing thread runs with a realtime priority. The destructor can block
   * for up to one sleep.
   */
  template <typename NodeT, std::size_t C = QueueCapacity, typename = std::enable_if_t<(C > 0)>>
  RealtimePublisher(
    NodeT && node, const std::string & topic_name, const rclcpp::QoS & qos,
    const rclcpp::PublisherOptions & options, std::chrono::nanoseconds sleep_poll_duration)
  {
    initialize(
      [&]() {
        return rclcpp::create_publisher<MessageT>(
          std::forward<NodeT>(node), topic_name, qos, options);
      },
      sleep_poll_duration);
  }

  /**
   * \brief Constructor for the realtime publisher
   *
   * Starts a dedicated thread for message publishing.
   * The publishing thread runs the publishingLoop() function to handle message
   * delivery in a non-realtime context.
   *
   * \param publisher the ROS publisher to wrap
   */
  [[deprecated("Use the constructor that creates the publisher internally instead.")]]
  explicit RealtimePublisher(PublisherSharedPtr publisher)
  {
    initialize([&]() { return publisher; });
  }

  /**
   * \brief Constructor for the realtime publisher wrapping a generic publisher interface
   *
   * Starts a dedicated thread for message publishing. Mainly intended for tests and benchmarks.
   *
   * \param publisher the publisher interface to wrap
   */
  explicit RealtimePublisher(std::shared_ptr<utils::PublisherInterface<MessageT>> publisher)
  {
    initialize([&]() { return publisher; });
  }

  /**
   * \brief Queue-mode constructor wrapping a generic publisher interface and setting the poll
   * sleep
   *
   * See the node constructor taking sleep_poll_duration for its meaning.
   */
  template <std::size_t C = QueueCapacity, typename = std::enable_if_t<(C > 0)>>
  RealtimePublisher(
    std::shared_ptr<utils::PublisherInterface<MessageT>> publisher,
    std::chrono::nanoseconds sleep_poll_duration)
  {
    initialize([&]() { return publisher; }, sleep_poll_duration);
  }

  /// Destructor
  ~RealtimePublisher()
  {
    RCLCPP_DEBUG(rclcpp::get_logger("realtime_tools"), "Waiting for publishing thread to stop....");
    stop();
    while (is_running()) {
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    RCLCPP_DEBUG(
      rclcpp::get_logger("realtime_tools"), "Publishing thread stopped, joining thread....");
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  /**
   * \brief Stop the realtime publisher
   *
   * Signals the publishing thread to exit by setting keep_running_ to false
   * and notifying the condition variable. This allows the publishing loop
   * to break out of its wait state and exit cleanly. In queue mode, messages that have not
   * been published yet are discarded.
   */
  void stop()
  {
    {
      std::unique_lock<std::mutex> lock(msg_mutex_);
      keep_running_ = false;
    }
    updated_cond_.notify_one();  // So the publishing loop can exit
  }

  /**
   * \brief Check if the realtime publisher is in a state to publish messages
   *
   * In queue mode, this means a slot is free. Only call it from the thread that calls
   * try_publish().
   *
   * \return true if the publisher is in a state to publish messages
  */
  bool can_publish() const
  {
    if constexpr (kQueueMode) {
      return !queue_.available_slots.empty();
    } else {
      std::unique_lock<std::mutex> lock(msg_mutex_, std::try_to_lock);
      return can_publish(lock);
    }
  }

  /**
   * \brief Try to publish the given message
   *
   * This method attempts to publish the given message if the publisher is in a state to do so.
   * It uses a try_lock to avoid blocking if the mutex is already held by another thread.
   *
   * In queue mode, it copies the message into a free slot without locks or syscalls, and fails
   * if all slots are taken. The copy only allocates if the message is larger than any message
   * previously stored in that slot. Only call it from one thread.
   *
   * \param [in] msg The message to publish
   * \return true if the message was successfully published, false otherwise
   */
  bool try_publish(const MessageT & msg)
  {
    if constexpr (kQueueMode) {
      std::size_t slot;
      if (!queue_.available_slots.pop(slot)) {
        return false;
      }
      queue_.msg_buffer[slot] = msg;
      return queue_.pending_slots.push(slot);
    } else {
      std::unique_lock<std::mutex> lock(msg_mutex_, std::try_to_lock);
      if (can_publish(lock)) {
        {
          std::unique_lock<std::mutex> scoped_lock(std::move(lock));
          msg_ = msg;
          turn_.store(State::NON_REALTIME, std::memory_order_release);
        }
        updated_cond_.notify_one();  // Notify the publishing thread
        return true;
      }
      return false;
    }
  }

  /**
   * \brief Get the thread object for the publishing thread.
   *
   * This can be used to set thread properties.
   */
  std::thread & get_thread() { return thread_; }

  /**
   * \brief Get the thread object for the publishing thread.
   *
   * This can be used to set thread properties.
   */
  const std::thread & get_thread() const { return thread_; }

  /**
   * \brief Get the mutex protecting the stored message. Not available in queue mode.
   */
  template <std::size_t C = QueueCapacity, typename = std::enable_if_t<C == 0>>
  std::mutex & get_mutex()
  {
    return msg_mutex_;
  }

  /**
   * \brief Get the mutex protecting the stored message. Not available in queue mode.
   */
  template <std::size_t C = QueueCapacity, typename = std::enable_if_t<C == 0>>
  const std::mutex & get_mutex() const
  {
    return msg_mutex_;
  }

private:
  template <typename PublisherCreator>
  void initialize(
    PublisherCreator && creator,
    std::chrono::nanoseconds sleep_poll_duration = kDefaultSleepPollDuration)
  {
    publisher_ = wrap(creator());
    is_running_ = false;
    keep_running_ = true;
    turn_ = State::LOOP_NOT_STARTED;

    if constexpr (kQueueMode) {
      queue_.sleep_poll_duration = sleep_poll_duration;
      for (std::size_t i = 0; i < kNumSlots; ++i) {
        // Cannot fail: the queue holds every slot.
        static_cast<void>(queue_.available_slots.push(i));
      }
      thread_ = std::thread(&RealtimePublisher::queuePublishingLoop, this);
    } else {
      thread_ = std::thread(&RealtimePublisher::publishingLoop, this);
    }

    // Wait for the thread to be ready before proceeding
    // This is important to ensure that the thread is properly initialized and ready to handle
    // messages before any other operations are performed on the RealtimePublisher instance.
    while (!thread_.joinable() ||
           turn_.load(std::memory_order_acquire) == State::LOOP_NOT_STARTED) {
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
  }

  static std::shared_ptr<utils::PublisherInterface<MessageT>> wrap(PublisherSharedPtr publisher)
  {
    return std::make_shared<utils::ROSPublisherWrapper<MessageT>>(publisher);
  }

  static std::shared_ptr<utils::PublisherInterface<MessageT>> wrap(
    std::shared_ptr<utils::PublisherInterface<MessageT>> publisher)
  {
    return publisher;
  }

  /**
   * \brief Check if the realtime publisher is in a state to publish messages
   * \param lock A unique_lock that is already acquired on the msg_mutex_
   * \return true if the publisher is in a state to publish messages
  */
  bool can_publish(std::unique_lock<std::mutex> & lock) const
  {
    return turn_.load(std::memory_order_acquire) == State::REALTIME && lock.owns_lock();
  }

  // non-copyable
  RealtimePublisher(const RealtimePublisher &) = delete;
  RealtimePublisher & operator=(const RealtimePublisher &) = delete;

  bool is_running() const { return is_running_; }

  /**
   * \brief Publishing loop (runs in separate thread)
   *
   * This is the main loop for the non-realtime publishing thread. It:
   * 1. Waits for new messages (State::NON_REALTIME)
   * 2. Copies the message data
   * 3. Publishes the message through the ROS publisher
   * 4. Returns to State::REALTIME to allow realtime updates
   *
   * The loop continues until keep_running_ is set to false.
   */
  void publishingLoop()
  {
    is_running_ = true;

    while (keep_running_) {
      MessageT outgoing;

      {
        turn_.store(State::REALTIME, std::memory_order_release);
        // Locks msg_ and copies it to outgoing
        std::unique_lock<std::mutex> lock_(msg_mutex_);
        updated_cond_.wait(lock_, [&] { return turn_ == State::NON_REALTIME || !keep_running_; });
        outgoing = msg_;
      }

      // Sends the outgoing message
      if (keep_running_) {
        publisher_->publish(outgoing);
      }
    }
    is_running_ = false;
  }

  /**
   * \brief Publishing loop for queue mode (runs in separate thread)
   *
   * Publishes pending slots in order and makes them available to the realtime thread again.
   * When none are pending, it sleeps for the configured poll duration.
   */
  void queuePublishingLoop()
  {
    is_running_ = true;
    turn_.store(State::REALTIME, std::memory_order_release);

    std::size_t slot;
    while (keep_running_) {
      if (!queue_.pending_slots.pop(slot)) {
        std::this_thread::sleep_for(queue_.sleep_poll_duration);
        continue;
      }

      try {
        publisher_->publish(queue_.msg_buffer[slot]);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(
          rclcpp::get_logger("realtime_tools"), "Failed to publish message: %s", e.what());
      }
      // Cannot fail: the queue holds every slot.
      static_cast<void>(queue_.available_slots.push(slot));
    }
    is_running_ = false;
  }

  /// QueueCapacity queued messages plus the one being published
  static constexpr std::size_t kNumSlots = QueueCapacity + 1;

  /// Queue mode state. Slot indices circulate between the two queues; messages stay in place.
  struct QueueState
  {
    /// Message storage, reused so that copies into it do not reallocate
    std::array<MessageT, kNumSlots> msg_buffer;
    /// Slots the realtime thread may write (publishing thread -> realtime thread)
    LockFreeSPSCQueue<std::size_t, kNumSlots> available_slots;
    /// Slots waiting to be published, in order (realtime thread -> publishing thread)
    LockFreeSPSCQueue<std::size_t, kNumSlots> pending_slots;
    /// Set before the publishing thread starts and not changed afterwards
    std::chrono::nanoseconds sleep_poll_duration{kDefaultSleepPollDuration};
  };
  struct NoQueueState
  {
  };

  std::conditional_t<kQueueMode, QueueState, NoQueueState> queue_;

  std::shared_ptr<utils::PublisherInterface<MessageT>> publisher_;
  std::atomic<bool> is_running_;
  std::atomic<bool> keep_running_;

  std::thread thread_;

  MessageT msg_;

  mutable std::mutex msg_mutex_;  // Protects msg_
  std::condition_variable updated_cond_;

  enum class State : int { REALTIME, NON_REALTIME, LOOP_NOT_STARTED };
  std::atomic<State> turn_;  // Who's turn is it to use msg_?
};

template <class MessageT, std::size_t QueueCapacity = 0>
using RealtimePublisherSharedPtr = std::shared_ptr<RealtimePublisher<MessageT, QueueCapacity>>;

}  // namespace realtime_tools
#endif  // REALTIME_TOOLS__REALTIME_PUBLISHER_HPP_
