// Copyright 2025 PAL Robotics S.L.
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

#ifndef REALTIME_TOOLS__LOCK_FREE_POOLED_QUEUE_HPP_
#define REALTIME_TOOLS__LOCK_FREE_POOLED_QUEUE_HPP_

#include <array>
#include <cstddef>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include "realtime_tools/lock_free_queue.hpp"

namespace realtime_tools
{
/**
 * @brief Wait-free SPSC queue for large or move-only types, backed by a preallocated pool.
 *
 * The elements live in a fixed pool of slots. Only slot indices travel through two
 * LockFreeSPSCQueues: one with the filled slots (producer -> consumer) and one with the free slots
 * (consumer -> producer). Elements are therefore never copied by the queue, can be move-only and are
 * written/read in place with produce()/consume().
 *
 * When Capacity > 0, slots are stored inline in a std::array<T, Capacity>. When Capacity == 0
 * (the default), the pool capacity is supplied at construction time and slots are allocated once
 * in a std::vector<T>.
 *
 * @tparam T Element type. Must be default constructible (all slots are constructed up front).
 * @tparam Capacity Compile-time number of slots in the pool, or 0 for runtime capacity.
 *
 * @note Exactly one producer thread (push/produce/write_available) and exactly one consumer thread
 * (pop/consume/empty/size).
 * @note When Capacity > 0, the queue holds Capacity * sizeof(T) bytes inline, so allocate it on
 * the heap or as a member if it is large.
 */
template <typename T, std::size_t Capacity = 0>
class LockFreePooledSPSCQueue
{
public:
  /// Construct a compile-time sized queue with all slots free.
  template <std::size_t C = Capacity, std::enable_if_t<(C > 0), int> = 0>
  LockFreePooledSPSCQueue()
  {
    for (std::size_t i = 0; i < Capacity; ++i) {
      (void)free_.push(i);  // cannot fail, the free queue has room for every slot
    }
  }

  /**
   * @brief Construct a compile-time sized queue and copy initial_value into every slot.
   *
   * Preallocates dynamically sized members (e.g. std::vector or std::string fields) up front so
   * subsequent in-place writes in produce() avoid reallocations.
   */
  template <
    std::size_t C = Capacity, typename U = T,
    std::enable_if_t<(C > 0) && std::is_same_v<U, T> && std::is_copy_assignable_v<U>, int> = 0>
  explicit LockFreePooledSPSCQueue(const T & initial_value)
  {
    slots_.fill(initial_value);
    for (std::size_t i = 0; i < Capacity; ++i) {
      (void)free_.push(i);
    }
  }

  /**
   * @brief Construct a runtime-sized queue with capacity default-constructed slots.
   * @param capacity Number of slots in the pool, must be > 0.
   * @throws std::invalid_argument If capacity is 0.
   */
  template <std::size_t C = Capacity, std::enable_if_t<C == 0, int> = 0>
  explicit LockFreePooledSPSCQueue(std::size_t capacity)
  : slots_(validate_capacity(capacity)), filled_(capacity), free_(capacity)
  {
    for (std::size_t i = 0; i < capacity; ++i) {
      (void)free_.push(i);
    }
  }

  /**
   * @brief Construct a runtime-sized queue with capacity copies of initial_value.
   * @param capacity Number of slots in the pool, must be > 0.
   * @param initial_value Prototype copied into every slot up front to preallocate buffers.
   * @throws std::invalid_argument If capacity is 0.
   */
  template <
    std::size_t C = Capacity, typename U = T,
    std::enable_if_t<C == 0 && std::is_same_v<U, T> && std::is_copy_constructible_v<U>, int> = 0>
  LockFreePooledSPSCQueue(std::size_t capacity, const T & initial_value)
  : slots_(validate_capacity(capacity), initial_value), filled_(capacity), free_(capacity)
  {
    for (std::size_t i = 0; i < capacity; ++i) {
      (void)free_.push(i);
    }
  }

  /**
   * @brief Fill a free slot in place and publish it to the consumer.
   * @param fill Callable invoked as fill(T &) with the slot to write. It must not throw: the slot
   * would be lost from the pool otherwise.
   * @return true If the slot was published, false if all slots are in use (nothing is called).
   * @note Producer thread only.
   */
  template <typename Fill>
  [[nodiscard]] bool produce(Fill && fill)
  {
    std::size_t index;
    if (!free_.pop(index)) {
      return false;
    }
    fill(slots_[index]);
    return filled_.push(index);  // cannot fail, at most Capacity indices exist
  }

  /**
   * @brief Move the value into a free slot and publish it to the consumer.
   * @return true If pushed, false if all slots are in use.
   * @note Only available if T is nothrow move assignable, a throwing assignment would lose the slot
   * from the pool.
   * @note Producer thread only. Uses T's move assignment into the preallocated slot, so use
   * produce() instead if that assignment can allocate or deallocate.
   */
  // SFINAE instead of a C++20 requires-clause so the header stays usable from C++17 code. U must be
  // T, otherwise an explicit push<U>() / pop<U>() would bypass the nothrow check on T.
  template <
    typename U = T,
    std::enable_if_t<std::is_same_v<U, T> && std::is_nothrow_move_assignable_v<U>, int> = 0>
  [[nodiscard]] bool push(T && value)
  {
    return produce([&value](T & slot) { slot = std::move(value); });
  }

  /**
   * @brief Read the oldest published slot in place and release it back to the pool.
   * @param use Callable invoked as use(T &) with the slot to read. It must not throw.
   * @return true If a slot was consumed, false if the queue is empty (nothing is called).
   * @note Consumer thread only.
   */
  template <typename Use>
  [[nodiscard]] bool consume(Use && use)
  {
    std::size_t index;
    if (!filled_.pop(index)) {
      return false;
    }
    use(slots_[index]);
    return free_.push(index);  // cannot fail, at most Capacity indices exist
  }

  /**
   * @brief Move the oldest element out of the queue.
   * @return true If an element was popped, false if the queue is empty.
   * @note Only available if T is nothrow move assignable, a throwing assignment would lose the slot
   * from the pool.
   * @note Consumer thread only.
   */
  template <
    typename U = T,
    std::enable_if_t<std::is_same_v<U, T> && std::is_nothrow_move_assignable_v<U>, int> = 0>
  [[nodiscard]] bool pop(T & out)
  {
    return consume([&out](T & slot) { out = std::move(slot); });
  }

  /// @return true if there is nothing to consume. Consumer thread only.
  bool empty() const { return filled_.empty(); }

  /// @return Number of filled slots available to consume. Consumer thread only.
  std::size_t size() const { return filled_.size(); }

  /// @return Number of free slots available to produce into. Producer thread only.
  std::size_t write_available() const { return free_.size(); }

  /// @return Total number of slots in the pool.
  std::size_t capacity() const { return slots_.size(); }

private:
  static std::size_t validate_capacity(std::size_t capacity)
  {
    if (capacity == 0) {
      throw std::invalid_argument("LockFreePooledSPSCQueue capacity must be greater than zero");
    }
    return capacity;
  }

  using SlotsStorage = std::conditional_t<Capacity == 0, std::vector<T>, std::array<T, Capacity>>;

  SlotsStorage slots_;
  LockFreeSPSCQueue<std::size_t, Capacity> filled_;
  LockFreeSPSCQueue<std::size_t, Capacity> free_;
};
}  // namespace realtime_tools
#endif  // REALTIME_TOOLS__LOCK_FREE_POOLED_QUEUE_HPP_
