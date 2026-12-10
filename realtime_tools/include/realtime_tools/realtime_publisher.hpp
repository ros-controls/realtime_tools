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
 * Author: Stuart Glaser
 */
#ifndef REALTIME_TOOLS__REALTIME_PUBLISHER_HPP_
#define REALTIME_TOOLS__REALTIME_PUBLISHER_HPP_

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>

#if defined(__has_include)
#if __has_include(<semaphore>)
#include <semaphore>
#endif
#endif

#if !(defined(__cpp_lib_semaphore) && __cpp_lib_semaphore >= 201907L)
#if defined(__unix__) && !defined(__APPLE__)
#include <semaphore.h>
#include <cerrno>
#else
#include <condition_variable>
#endif
#endif

#include "rclcpp/create_publisher.hpp"
#include "rclcpp/publisher.hpp"
#include "realtime_tools/lock_free_pooled_queue.hpp"

namespace realtime_tools
{
namespace detail
{
#if defined(__cpp_lib_semaphore) && __cpp_lib_semaphore >= 201907L
using WakeSemaphore = std::binary_semaphore;
#elif defined(__unix__) && !defined(__APPLE__)
class WakeSemaphore
{
public:
  explicit WakeSemaphore(int initial)
  {
    if (sem_init(&sem_, 0, initial > 0 ? 1u : 0u) != 0) {
      throw std::runtime_error("Failed to initialize POSIX semaphore for RealtimePublisher");
    }
  }

  ~WakeSemaphore() { sem_destroy(&sem_); }

  WakeSemaphore(const WakeSemaphore &) = delete;
  WakeSemaphore & operator=(const WakeSemaphore &) = delete;

  void release() { (void)sem_post(&sem_); }

  void acquire()
  {
    while (sem_wait(&sem_) == -1 && errno == EINTR) {
    }
  }

private:
  sem_t sem_{};
};
#else
// Fallback for non-POSIX C++17 builds without <semaphore>. Locking mutex_ on release()
// only occurs when the consumer thread is idle/sleeping, but is not strictly lock-free.
class WakeSemaphore
{
public:
  explicit WakeSemaphore(int initial) : signaled_(initial > 0) {}

  void release()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      signaled_ = true;
    }
    cv_.notify_one();
  }

  void acquire()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [this]() { return signaled_; });
    signaled_ = false;
  }

private:
  std::mutex mutex_;
  std::condition_variable cv_;
  bool signaled_;
};
#endif
}  // namespace detail

/**
 * \brief Realtime-safe wrapper around rclcpp::Publisher backed by a lock-free pooled queue.
 *
 * \note C++20 builds (with \c <semaphore>) and POSIX/Linux C++17 builds use a lock-free binary
 * semaphore to wake the publishing thread. Do not share a \c RealtimePublisher instance across
 * translation units compiled with different C++ standards (C++17 vs C++20), as the internal
 * semaphore representation may differ.
 */
template <class MessageT>
class RealtimePublisher
{
public:
  /// Provide various typedefs to resemble the rclcpp::Publisher type
  using PublisherType = rclcpp::Publisher<MessageT>;
  using PublisherSharedPtr = typename rclcpp::Publisher<MessageT>::SharedPtr;

  using PublishedType = typename rclcpp::TypeAdapter<MessageT>::custom_type;
  using ROSMessageType = typename rclcpp::TypeAdapter<MessageT>::ros_message_type;

  RCLCPP_SMART_PTR_DEFINITIONS(RealtimePublisher<MessageT>)

  /**
   * \brief Constructor for the realtime publisher that creates the publisher internally
   *
   * Starts a dedicated thread for message publishing backed by a fixed-capacity
   * lock-free pooled queue.
   *
   * \param node the node (or node interface/pointer) to create the publisher for
   * \param topic_name the topic name on which we want to publish
   * \param qos the QoS settings for the publisher
   * \param options the publisher options
   * \param queue_size capacity of the internal message queue (must be > 0, defaults to 1)
   * \throws std::invalid_argument if queue_size is 0
   */
  template <typename NodeT>
  explicit RealtimePublisher(
    NodeT && node, const std::string & topic_name, const rclcpp::QoS & qos,
    const rclcpp::PublisherOptions & options = rclcpp::PublisherOptions(),
    std::size_t queue_size = 1)
  : msg_queue_(queue_size)
  {
    initialize([&]() {
      return rclcpp::create_publisher<MessageT>(
        std::forward<NodeT>(node), topic_name, qos, options);
    });
  }

  /**
   * \brief Constructor for the realtime publisher with an explicit queue size
   *
   * \param node the node (or node interface/pointer) to create the publisher for
   * \param topic_name the topic name on which we want to publish
   * \param qos the QoS settings for the publisher
   * \param queue_size capacity of the internal message queue (must be > 0)
   * \throws std::invalid_argument if queue_size is 0
   */
  template <typename NodeT>
  explicit RealtimePublisher(
    NodeT && node, const std::string & topic_name, const rclcpp::QoS & qos, std::size_t queue_size)
  : RealtimePublisher(
      std::forward<NodeT>(node), topic_name, qos, rclcpp::PublisherOptions(), queue_size)
  {
  }

  /**
   * \brief Constructor with preallocated queue slots initialized from initial_msg
   *
   * Copies initial_msg into every queue slot up front so dynamically sized fields
   * (such as std::vector or std::string) are preallocated before the realtime loop starts.
   *
   * \param node the node (or node interface/pointer) to create the publisher for
   * \param topic_name the topic name on which we want to publish
   * \param qos the QoS settings for the publisher
   * \param options the publisher options
   * \param queue_size capacity of the internal message queue (must be > 0)
   * \param initial_msg prototype message copied into each preallocated queue slot
   * \throws std::invalid_argument if queue_size is 0
   */
  template <typename NodeT>
  explicit RealtimePublisher(
    NodeT && node, const std::string & topic_name, const rclcpp::QoS & qos,
    const rclcpp::PublisherOptions & options, std::size_t queue_size, const MessageT & initial_msg)
  : msg_queue_(queue_size, initial_msg)
  {
    initialize([&]() {
      return rclcpp::create_publisher<MessageT>(
        std::forward<NodeT>(node), topic_name, qos, options);
    });
  }

  /**
   * \brief Constructor with explicit queue size and preallocated slots initialized from initial_msg
   *
   * \param node the node (or node interface/pointer) to create the publisher for
   * \param topic_name the topic name on which we want to publish
   * \param qos the QoS settings for the publisher
   * \param queue_size capacity of the internal message queue (must be > 0)
   * \param initial_msg prototype message copied into each preallocated queue slot
   * \throws std::invalid_argument if queue_size is 0
   */
  template <typename NodeT>
  explicit RealtimePublisher(
    NodeT && node, const std::string & topic_name, const rclcpp::QoS & qos, std::size_t queue_size,
    const MessageT & initial_msg)
  : RealtimePublisher(
      std::forward<NodeT>(node), topic_name, qos, rclcpp::PublisherOptions(), queue_size,
      initial_msg)
  {
  }

  /**
   * \brief Constructor for the realtime publisher
   *
   * Starts a dedicated thread for message publishing.
   * The publishing thread runs the publishingLoop() function to handle message
   * delivery in a non-realtime context.
   *
   * \param publisher the ROS publisher to wrap
   * \param queue_size capacity of the internal message queue (must be > 0, defaults to 1)
   * \throws std::invalid_argument if publisher is null or queue_size is 0
   */
  [[deprecated("Use the constructor that creates the publisher internally instead.")]]
  explicit RealtimePublisher(PublisherSharedPtr publisher, std::size_t queue_size = 1)
  : msg_queue_(queue_size)
  {
    initialize([&]() { return publisher; });
  }

  /// Destructor
  ~RealtimePublisher()
  {
    RCLCPP_DEBUG(rclcpp::get_logger("realtime_tools"), "Waiting for publishing thread to stop....");
    stop();
    if (thread_.joinable()) {
      thread_.join();
    }
    RCLCPP_DEBUG(rclcpp::get_logger("realtime_tools"), "Publishing thread stopped and joined.");
  }

  /**
   * \brief Stop the realtime publisher
   *
   * Signals the publishing thread to exit by setting keep_running_ to false
   * and waking it if idle. Any messages still queued when stop() is called are
   * not published.
   */
  void stop()
  {
    keep_running_.store(false, std::memory_order_seq_cst);
    if (consumer_sleeping_.exchange(false, std::memory_order_seq_cst)) {
      wake_sem_.release();
    }
  }

  /**
   * \brief Get the configured capacity of the internal message queue.
   * \return Maximum number of messages that can be buffered concurrently.
   */
  std::size_t queue_capacity() const { return msg_queue_.capacity(); }

  /**
   * \brief Check if the realtime publisher can accept a message right now
   * \return true if the publishing thread is active and at least one queue slot is free
   */
  bool can_publish() const
  {
    return is_running() && keep_running_.load(std::memory_order_acquire) &&
           !producer_busy_.load(std::memory_order_acquire) && msg_queue_.write_available() > 0;
  }

  /**
   * \brief Try to enqueue a message for publishing without blocking
   *
   * Copies \p msg into a preallocated slot in the internal queue and wakes the
   * publishing thread if idle. Returns false immediately if the publisher is
   * stopped, the queue is full, or another producer call is in progress.
   *
   * \param [in] msg The message to publish
   * \return true if the message was enqueued, false otherwise
   */
  bool try_publish(const MessageT & msg)
  {
    return try_publish([&msg](MessageT & slot) { slot = msg; });
  }

  /**
   * \brief Try to fill a preallocated queue slot in place and enqueue it without blocking
   *
   * Avoids copying \p MessageT on the realtime thread. When slots are preallocated
   * (e.g. via the initial_msg constructor), \p fill can write directly into existing
   * buffers without heap allocation.
   *
   * \param [in] fill Callable invoked as fill(MessageT &) when a free slot is available.
   *                  It must not throw, otherwise the slot would be lost from the pool.
   * \return true if a slot was filled and enqueued, false otherwise
   */
  template <typename Fill, std::enable_if_t<std::is_invocable_v<Fill, MessageT &>, int> = 0>
  bool try_publish(Fill && fill)
  {
    if (!is_running() || !keep_running_.load(std::memory_order_acquire)) {
      return false;
    }
    if (producer_busy_.exchange(true, std::memory_order_acquire)) {
      return false;
    }
    struct ProducerGuard
    {
      std::atomic<bool> & flag;
      ~ProducerGuard() { flag.store(false, std::memory_order_release); }
    } guard{producer_busy_};

    if (!msg_queue_.produce(std::forward<Fill>(fill))) {
      return false;
    }
    notify_consumer();
    return true;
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
   * \brief Get the legacy mutex kept only for source compatibility.
   *
   * \warning RealtimePublisher now uses a lock-free queue and does not lock this mutex internally.
   * Locking it provides no synchronization with try_publish() or the publishing thread.
   */
  [[deprecated(
    "RealtimePublisher now uses a lock-free queue; locking this mutex no longer synchronizes "
    "publishing.")]]
  std::mutex & get_mutex()
  {
    return msg_mutex_;
  }

  /**
   * \brief Get the legacy mutex kept only for source compatibility.
   *
   * \warning RealtimePublisher now uses a lock-free queue and does not lock this mutex internally.
   * Locking it provides no synchronization with try_publish() or the publishing thread.
   */
  [[deprecated(
    "RealtimePublisher now uses a lock-free queue; locking this mutex no longer synchronizes "
    "publishing.")]]
  const std::mutex & get_mutex() const
  {
    return msg_mutex_;
  }

private:
  template <typename PublisherCreator>
  void initialize(PublisherCreator && creator)
  {
    publisher_ = creator();
    if (!publisher_) {
      throw std::invalid_argument("RealtimePublisher requires a non-null publisher");
    }
    is_running_.store(false, std::memory_order_relaxed);
    keep_running_.store(true, std::memory_order_relaxed);

    thread_ = std::thread(&RealtimePublisher::publishingLoop, this);

    // Wait until the publishing loop has entered its active state before returning.
    while (!thread_.joinable() || !is_running()) {
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
  }

  void notify_consumer()
  {
    pending_seq_.fetch_add(1, std::memory_order_seq_cst);
    if (
      consumer_sleeping_.load(std::memory_order_seq_cst) &&
      consumer_sleeping_.exchange(false, std::memory_order_seq_cst)) {
      wake_sem_.release();
    }
  }

  // non-copyable
  RealtimePublisher(const RealtimePublisher &) = delete;
  RealtimePublisher & operator=(const RealtimePublisher &) = delete;

  bool is_running() const { return is_running_.load(std::memory_order_acquire); }

  /**
   * \brief Publishing loop (runs in separate thread)
   *
   * Drains queued messages in FIFO order and publishes each slot directly from the
   * preallocated pool, sleeping when the queue is empty until woken by try_publish()
   * or stop().
   */
  void publishingLoop()
  {
    is_running_.store(true, std::memory_order_release);

    while (keep_running_.load(std::memory_order_acquire)) {
      const std::uint64_t seen_seq = pending_seq_.load(std::memory_order_acquire);

      while (keep_running_.load(std::memory_order_acquire) &&
             msg_queue_.consume([&](MessageT & slot) { publisher_->publish(slot); })) {
      }

      if (!keep_running_.load(std::memory_order_acquire)) {
        break;
      }

      consumer_sleeping_.store(true, std::memory_order_seq_cst);

      if (
        pending_seq_.load(std::memory_order_seq_cst) != seen_seq || !msg_queue_.empty() ||
        !keep_running_.load(std::memory_order_seq_cst)) {
        if (!consumer_sleeping_.exchange(false, std::memory_order_seq_cst)) {
          // A waker already claimed the sleeping state and will release wake_sem_.
          wake_sem_.acquire();
        }
        continue;
      }

      wake_sem_.acquire();
    }

    is_running_.store(false, std::memory_order_release);
  }

  PublisherSharedPtr publisher_;
  LockFreePooledSPSCQueue<MessageT> msg_queue_;
  std::atomic<bool> is_running_{false};
  std::atomic<bool> keep_running_{false};
  std::atomic<bool> producer_busy_{false};
  std::atomic<std::uint64_t> pending_seq_{0};
  std::atomic<bool> consumer_sleeping_{false};
  detail::WakeSemaphore wake_sem_{0};

  mutable std::mutex msg_mutex_;
  std::thread thread_;
};

template <class MessageT>
using RealtimePublisherSharedPtr = std::shared_ptr<RealtimePublisher<MessageT>>;

}  // namespace realtime_tools
#endif  // REALTIME_TOOLS__REALTIME_PUBLISHER_HPP_
