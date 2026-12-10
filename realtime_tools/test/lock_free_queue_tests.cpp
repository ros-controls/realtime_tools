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

#include <gmock/gmock.h>
#include <memory>
#include <stdexcept>
#include <thread>
#include <vector>

#include <realtime_tools/lock_free_pooled_queue.hpp>
#include <realtime_tools/lock_free_queue.hpp>

using realtime_tools::LockFreeMPMCQueue;
using realtime_tools::LockFreeSPSCQueue;

class DefaultConstructable
{
public:
  DefaultConstructable() : number_(42) {}
  int number_;
};

TEST(LockFreeSPSCQueue, default_construct)
{
  const auto default_construct_test_lambda = [](auto & queue) {
    DefaultConstructable obj1;
    ASSERT_EQ(10, queue.capacity());
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    ASSERT_FALSE(queue.pop(obj1)) << "Buffer should be empty";
    ASSERT_TRUE(queue.push(DefaultConstructable())) << "Buffer should have space for one element";
    ASSERT_EQ(10, queue.capacity());
    ASSERT_EQ(1, queue.size()) << "Buffer should have one element";
    ASSERT_TRUE(queue.pop(obj1));
    ASSERT_TRUE(queue.is_lock_free());
    ASSERT_EQ(10, queue.capacity());
    ASSERT_EQ(42, obj1.number_);
  };

  LockFreeSPSCQueue<DefaultConstructable> queue_1(10);
  LockFreeSPSCQueue<DefaultConstructable, 10> queue_2;
  default_construct_test_lambda(queue_1);
  default_construct_test_lambda(queue_2);
}

TEST(LockFreeSPSCQueue, initialize_value)
{
  const auto initialize_value_test = [](auto & queue) {
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    ASSERT_TRUE(queue.push(3.14)) << "Buffer should have space for one element";
    ASSERT_EQ(1, queue.size()) << "Buffer should have one element";
    ASSERT_TRUE(queue.is_lock_free());
    double obj1;
    ASSERT_TRUE(queue.pop(obj1));
    ASSERT_DOUBLE_EQ(3.14, obj1);
    ASSERT_EQ(0, queue.size()) << "Buffer should be empty";
    ASSERT_TRUE(queue.empty());
    ASSERT_TRUE(queue.push(2.71)) << "Buffer should have space for one element";
    ASSERT_EQ(1, queue.size()) << "Buffer should have one element";
    int obj2;
    ASSERT_TRUE(queue.pop(obj2));
    ASSERT_EQ(2, obj2);
    ASSERT_EQ(0, queue.size()) << "Buffer should be empty";
    ASSERT_TRUE(queue.empty());
    ASSERT_TRUE(queue.push(6));
    ASSERT_TRUE(queue.pop(obj1));
    ASSERT_EQ(6, obj1);
  };

  LockFreeSPSCQueue<double, 10> queue_1;
  LockFreeSPSCQueue<double> queue_2(10);
  initialize_value_test(queue_1);
  initialize_value_test(queue_2);
}

TEST(LockFreeSPSCQueue, test_push)
{
  const auto push_test_lambda = [](auto & queue) {
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    for (auto i = 1; i <= 10; i++) {
      ASSERT_TRUE(queue.push(i)) << "Buffer should have space for element as size is 10";
      ASSERT_EQ(i, queue.size());
      ASSERT_EQ(10, queue.capacity());
    }
    ASSERT_FALSE(queue.push(11)) << "Buffer should not have space for element as size is 10";
    ASSERT_EQ(10, queue.size());
    ASSERT_FALSE(queue.empty());
  };

  LockFreeSPSCQueue<double, 10> queue_1;
  LockFreeSPSCQueue<double> queue_2(10);
  push_test_lambda(queue_1);
  push_test_lambda(queue_2);
}

TEST(LockFreeSPSCQueue, test_pop)
{
  const auto pop_test_lambda = [](auto & queue) {
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    for (auto i = 1; i <= 10; i++) {
      ASSERT_TRUE(queue.push(i)) << "Buffer should have space for element as size is 10";
      ASSERT_EQ(i, queue.size());
    }
    for (auto i = 1; i <= 10; i++) {
      double obj1 = -10;
      ASSERT_TRUE(queue.pop(obj1));
      ASSERT_EQ(i, obj1);
      ASSERT_EQ(10 - i, queue.size());
    }
    double obj1;
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    ASSERT_FALSE(queue.pop(obj1)) << "Buffer should be empty";
  };

  LockFreeSPSCQueue<double, 10> queue_1;
  LockFreeSPSCQueue<double> queue_2(10);
  pop_test_lambda(queue_1);
  pop_test_lambda(queue_2);
}

TEST(LockFreeSPSCQueue, test_get_latest)
{
  const auto get_latest_test = [](auto & queue) {
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    for (auto i = 1; i <= 10; i++) {
      ASSERT_TRUE(queue.push(i)) << "Buffer should have space for element as size is 10";
      ASSERT_EQ(i, queue.size());
    }
    double obj1 = -10;
    ASSERT_TRUE(queue.get_latest(obj1));
    ASSERT_EQ(10, obj1);
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    ASSERT_EQ(0, queue.size());
    ASSERT_FALSE(queue.get_latest(obj1));
  };

  LockFreeSPSCQueue<double, 10> queue_1;
  LockFreeSPSCQueue<double> queue_2(10);
  get_latest_test(queue_1);
  get_latest_test(queue_2);
}

TEST(LockFreeSPSCQueue, test_bounded_push)
{
  const auto bounded_push_test = [](auto & queue) {
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    for (auto i = 1; i <= 25; i++) {
      ASSERT_TRUE(queue.bounded_push(i)) << "Buffer should have space for element as size is 10";
      ASSERT_EQ(std::min(i, 10), queue.size());
      ASSERT_EQ(10, queue.capacity());
    }
    ASSERT_EQ(10, queue.size());
    ASSERT_EQ(10, queue.capacity());

    // when we start popping, the pop-ed elements should start from 16
    for (auto i = 1u; i <= queue.capacity(); i++) {
      double obj1;
      ASSERT_TRUE(queue.pop(obj1));
      ASSERT_EQ(i + 15, obj1);
      ASSERT_EQ(queue.capacity() - i, queue.size());
    }
    double obj1;
    ASSERT_FALSE(queue.pop(obj1));
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
  };

  LockFreeSPSCQueue<double, 10> queue_1;
  LockFreeSPSCQueue<double> queue_2(10);
  bounded_push_test(queue_1);
  bounded_push_test(queue_2);
}

TEST(LockFreeSPSCQueue, test_lockfree_queue_push)
{
  const auto lockfree_queue_push_test = [](auto & queue) {
    int producer_count = 0;
    std::atomic_int consumer_count(0);
    std::atomic_bool done(false);

    const int iterations = 1000000;

    std::thread producer([&]() {
      for (int i = 0; i < iterations; ++i) {
        while (!queue.push(i)) {
          std::this_thread::yield();
        }
        ++producer_count;
      }
    });

    std::thread consumer([&]() {
      int value;
      while (!done) {
        while (queue.pop(value)) {
          ++consumer_count;
        }
      }
      while (queue.pop(value)) {
        ++consumer_count;
      }
    });

    producer.join();
    done = true;
    consumer.join();

    ASSERT_EQ(producer_count, consumer_count);
    ASSERT_EQ(producer_count, iterations);
    ASSERT_EQ(consumer_count, iterations);
  };

  LockFreeSPSCQueue<int> queue_1(100);
  LockFreeSPSCQueue<int, 100> queue_2;
  lockfree_queue_push_test(queue_1);
  lockfree_queue_push_test(queue_2);
}

TEST(LockFreeMPMCQueue, default_construct)
{
  const auto default_construct_test = [](auto & queue) {
    DefaultConstructable obj1;
    ASSERT_EQ(10, queue.capacity());
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    ASSERT_FALSE(queue.pop(obj1)) << "Buffer should be empty";
    ASSERT_TRUE(queue.push(DefaultConstructable())) << "Buffer should have space for one element";
    ASSERT_EQ(10, queue.capacity());
    ASSERT_TRUE(queue.is_lock_free());
    ASSERT_TRUE(queue.pop(obj1));
    ASSERT_EQ(10, queue.capacity());
    ASSERT_EQ(42, obj1.number_);
  };

  LockFreeMPMCQueue<DefaultConstructable, 10> queue_1;
  LockFreeMPMCQueue<DefaultConstructable> queue_2(10);
  default_construct_test(queue_1);
  default_construct_test(queue_2);
}

TEST(LockFreeMPMCQueue, initialize_value)
{
  const auto initialize_value_test = [](auto & queue) {
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    ASSERT_TRUE(queue.push(3.14)) << "Buffer should have space for one element";
    ASSERT_TRUE(queue.is_lock_free());
    double obj1;
    ASSERT_TRUE(queue.pop(obj1));
    ASSERT_DOUBLE_EQ(3.14, obj1);
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    ASSERT_TRUE(queue.push(2.71)) << "Buffer should have space for one element";
    int obj2;
    ASSERT_TRUE(queue.pop(obj2));
    ASSERT_EQ(2, obj2);
    ASSERT_TRUE(queue.empty());
    ASSERT_TRUE(queue.push(6));
    ASSERT_TRUE(queue.pop(obj1));
    ASSERT_EQ(6, obj1);
  };

  LockFreeMPMCQueue<double, 10> queue_1;
  LockFreeMPMCQueue<double> queue_2(10);
  initialize_value_test(queue_1);
  initialize_value_test(queue_2);
}

TEST(LockFreeMPMCQueue, test_push)
{
  const auto push_test_lambda = [](auto & queue) {
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    for (auto i = 1; i <= 10; i++) {
      ASSERT_TRUE(queue.push(i)) << "Buffer should have space for element as size is 10";
      ASSERT_EQ(10, queue.capacity());
    }
    ASSERT_FALSE(queue.push(11)) << "Buffer should not have space for element as size is 10";
    ASSERT_FALSE(queue.empty());
  };

  LockFreeMPMCQueue<double, 10> queue_1;
  LockFreeMPMCQueue<double> queue_2(10);
  push_test_lambda(queue_1);
  push_test_lambda(queue_2);
}

TEST(LockFreeMPMCQueue, test_pop)
{
  const auto pop_test_lambda = [](auto & queue) {
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    for (auto i = 1; i <= 10; i++) {
      ASSERT_TRUE(queue.push(i)) << "Buffer should have space for element as size is 10";
    }
    for (auto i = 1; i <= 10; i++) {
      double obj1;
      ASSERT_TRUE(queue.pop(obj1));
      ASSERT_EQ(i, obj1);
    }
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    double obj1;
    ASSERT_FALSE(queue.pop(obj1)) << "Buffer should be empty";
  };

  LockFreeMPMCQueue<double, 10> queue_1;
  LockFreeMPMCQueue<double> queue_2(10);
  pop_test_lambda(queue_1);
  pop_test_lambda(queue_2);
}

TEST(LockFreeMPMCQueue, test_get_latest)
{
  const auto get_latest_test_lambda = [](auto & queue) {
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    for (auto i = 1; i <= 10; i++) {
      ASSERT_TRUE(queue.push(i)) << "Buffer should have space for element as size is 10";
    }
    ASSERT_FALSE(queue.empty()) << "Buffer should not be empty";
    double obj1;
    ASSERT_TRUE(queue.get_latest(obj1));
    ASSERT_EQ(10, obj1);
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    ASSERT_FALSE(queue.get_latest(obj1));
  };

  LockFreeMPMCQueue<double, 10> queue_1;
  LockFreeMPMCQueue<double> queue_2(10);
  get_latest_test_lambda(queue_1);
  get_latest_test_lambda(queue_2);
}

TEST(LockFreeMPMCQueue, test_bounded_push)
{
  const auto bounded_push_test = [](auto & queue) {
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
    for (auto i = 1; i <= 25; i++) {
      ASSERT_TRUE(queue.bounded_push(i)) << "Buffer should have space for element as size is 10";
      ASSERT_EQ(10, queue.capacity());
    }
    ASSERT_EQ(10, queue.capacity());

    // when we start popping, the pop-ed elements should start from 16
    for (auto i = 1u; i <= queue.capacity(); i++) {
      double obj1 = -10.0;
      ASSERT_TRUE(queue.pop(obj1));
      ASSERT_EQ(i + 15, obj1);
    }
    double obj1;
    ASSERT_FALSE(queue.pop(obj1));
    ASSERT_TRUE(queue.empty()) << "Buffer should be empty";
  };

  LockFreeMPMCQueue<double, 10> queue_1;
  LockFreeMPMCQueue<double> queue_2(10);
  bounded_push_test(queue_1);
  bounded_push_test(queue_2);
}

TEST(LockFreeMPMCQueue, test_lockfree_queue_push)
{
  const auto test_queue = [](auto & queue) {
    int producer_count = 0;
    std::atomic_int consumer_count(0);
    std::atomic_bool done(false);

    const int iterations = 1000000;

    std::thread producer([&]() {
      for (int i = 0; i < iterations; ++i) {
        while (!queue.push(i)) {
          std::this_thread::yield();
        }
        ++producer_count;
      }
    });

    std::thread consumer([&]() {
      int value;
      while (!done) {
        while (queue.pop(value)) {
          ++consumer_count;
        }
      }
      while (queue.pop(value)) {
        ++consumer_count;
      }
    });

    producer.join();
    done = true;
    consumer.join();

    ASSERT_EQ(producer_count, consumer_count);
    ASSERT_EQ(producer_count, iterations);
    ASSERT_EQ(consumer_count, iterations);
  };

  LockFreeMPMCQueue<int, 100> queue_1;
  LockFreeMPMCQueue<int> queue_2(100);
  test_queue(queue_1);
  test_queue(queue_2);
}

TEST(LockFreeMPMCQueue, test_lockfree_queue_bounded_push)
{
  const auto bounded_push_test = [](auto & queue) {
    std::atomic_int producer_count = 0;
    std::atomic_int consumer_count(0);
    std::atomic_bool done(false);

    const int iterations = 1000000;

    std::thread producer([&]() {
      for (auto j = 0; j < iterations; ++j) {
        ASSERT_TRUE(queue.bounded_push(j));
        ASSERT_EQ(100, queue.capacity());
        ++producer_count;
      }
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    std::cerr << "producer_count: " << producer_count << std::endl;

    std::thread consumer([&]() {
      int value;
      while (!done && queue.pop(value)) {
        ++consumer_count;
        std::this_thread::yield();
      }
      while (queue.pop(value)) {
        ++consumer_count;
      }
    });

    producer.join();
    done = true;
    consumer.join();

    std::cerr << "producer_count: " << producer_count << std::endl;
    std::cerr << "consumer_count: " << consumer_count << std::endl;
    std::cerr << "iterations: " << iterations << std::endl;
    ASSERT_GT(producer_count, consumer_count);
    ASSERT_EQ(producer_count, iterations);
    ASSERT_GT(iterations, consumer_count);
  };

  LockFreeMPMCQueue<int, 100> queue_1;
  LockFreeMPMCQueue<int> queue_2(100);
  bounded_push_test(queue_1);
  bounded_push_test(queue_2);
}

namespace
{
struct Base
{
};
struct Derived : Base
{
};

template <typename Queue, typename U, typename = void>
struct can_push : std::false_type
{
};
template <typename Queue, typename U>
struct can_push<
  Queue, U, std::void_t<decltype(std::declval<Queue &>().push(std::declval<const U &>()))>>
: std::true_type
{
};
}  // namespace

TEST(LockFreeQueue, push_accepts_only_types_convertible_to_the_stored_type)
{
  using Queue = LockFreeSPSCQueue<Derived, 10>;
  // Derived -> Base is convertible, but Base -> Derived is not, so pushing a Base must be rejected
  static_assert(!can_push<Queue, Base>::value, "Base must not be pushable into a Derived queue");
  static_assert(can_push<LockFreeSPSCQueue<Base, 10>, Derived>::value, "Derived is a Base");
  SUCCEED();
}

TEST(LockFreeQueue, no_virtual_destructor)
{
  // The queue has no virtual functions, a vtable pointer is pure overhead
  static_assert(!std::has_virtual_destructor_v<LockFreeSPSCQueue<int, 10>>);
  static_assert(!std::has_virtual_destructor_v<LockFreeMPMCQueue<int, 10>>);
  SUCCEED();
}

TEST(LockFreeQueue, traits_are_not_in_the_anonymous_namespace)
{
  // Reachable by name only if they live in a named namespace (not leaked per translation unit)
  static_assert(
    realtime_tools::detail::is_spsc_queue<boost::lockfree::spsc_queue<int>>::value,
    "trait must be in realtime_tools::detail");
  SUCCEED();
}

namespace
{
struct AssignCounter
{
  static inline int copy_assignments = 0;
  AssignCounter() = default;
  explicit AssignCounter(int v) : value(v) {}
  AssignCounter(const AssignCounter &) = default;
  AssignCounter & operator=(const AssignCounter & other)
  {
    ++copy_assignments;
    value = other.value;
    return *this;
  }
  int value = 0;
};
}  // namespace

TEST(LockFreeSPSCQueue, get_latest_does_not_copy_the_skipped_elements)
{
  LockFreeSPSCQueue<AssignCounter, 10> queue;
  for (int i = 0; i < 5; i++) {
    ASSERT_TRUE(queue.push(AssignCounter(i)));
  }
  AssignCounter latest;
  AssignCounter::copy_assignments = 0;
  ASSERT_TRUE(queue.get_latest(latest));
  EXPECT_EQ(4, latest.value);
  EXPECT_TRUE(queue.empty());
  EXPECT_LE(AssignCounter::copy_assignments, 1) << "Only the latest element should be copied out";
}

using realtime_tools::LockFreePooledSPSCQueue;

TEST(LockFreePooledSPSCQueue, push_and_pop_a_move_only_type)
{
  LockFreePooledSPSCQueue<std::unique_ptr<int>, 4> queue;
  ASSERT_TRUE(queue.empty());
  ASSERT_TRUE(queue.push(std::make_unique<int>(7)));
  ASSERT_FALSE(queue.empty());
  std::unique_ptr<int> out;
  ASSERT_TRUE(queue.pop(out));
  ASSERT_NE(nullptr, out);
  EXPECT_EQ(7, *out);
  EXPECT_FALSE(queue.pop(out)) << "Queue should be empty";
}

TEST(LockFreePooledSPSCQueue, push_fails_when_all_slots_are_in_use_and_slots_are_recycled)
{
  LockFreePooledSPSCQueue<int, 3> queue;
  for (int round = 0; round < 3; round++) {
    for (int i = 0; i < 3; i++) {
      ASSERT_TRUE(queue.push(10 * round + i));
    }
    ASSERT_FALSE(queue.push(99)) << "Pool is exhausted";
    for (int i = 0; i < 3; i++) {
      int out = -1;
      ASSERT_TRUE(queue.pop(out));
      EXPECT_EQ(10 * round + i, out) << "FIFO order must be kept";
    }
  }
}

TEST(LockFreePooledSPSCQueue, produce_and_consume_work_in_place)
{
  LockFreePooledSPSCQueue<std::array<int, 3>, 2> queue;
  ASSERT_TRUE(queue.produce([](auto & slot) { slot = {{1, 2, 3}}; }));
  int sum = 0;
  ASSERT_TRUE(queue.consume([&sum](auto & slot) { sum = slot[0] + slot[1] + slot[2]; }));
  EXPECT_EQ(6, sum);
  EXPECT_FALSE(queue.consume([](auto &) { FAIL() << "Queue is empty"; }));
}

TEST(LockFreePooledSPSCQueue, producer_and_consumer_threads)
{
  LockFreePooledSPSCQueue<std::unique_ptr<int>, 8> queue;
  constexpr int count = 100000;
  std::thread producer([&]() {
    for (int i = 0; i < count; i++) {
      while (!queue.push(std::make_unique<int>(i))) {
        std::this_thread::yield();
      }
    }
  });
  int expected = 0;
  while (expected < count) {
    std::unique_ptr<int> out;
    if (queue.pop(out)) {
      EXPECT_EQ(expected, *out) << "FIFO order must be kept";
      expected++;
    }
  }
  producer.join();
}

namespace
{
struct OnlyRvalueConvertible
{
  operator int() && { return 1; }
};

struct ThrowingMove
{
  ThrowingMove() = default;
  ThrowingMove(ThrowingMove &&) noexcept(false) = default;
  ThrowingMove & operator=(ThrowingMove &&) noexcept(false) { return *this; }
};

template <typename Queue, typename Elem, typename = void>
struct can_push_rvalue : std::false_type
{
};
template <typename Queue, typename Elem>
struct can_push_rvalue<
  Queue, Elem, std::void_t<decltype(std::declval<Queue &>().push(std::declval<Elem &&>()))>>
: std::true_type
{
};

template <typename Queue, typename Elem, typename = void>
struct can_pop : std::false_type
{
};
template <typename Queue, typename Elem>
struct can_pop<
  Queue, Elem, std::void_t<decltype(std::declval<Queue &>().pop(std::declval<Elem &>()))>>
: std::true_type
{
};

// Same as above but with an explicit template argument, which must not bypass the T constraint
template <typename Queue, typename Elem, typename U, typename = void>
struct can_push_rvalue_as : std::false_type
{
};
template <typename Queue, typename Elem, typename U>
struct can_push_rvalue_as<
  Queue, Elem, U,
  std::void_t<decltype(std::declval<Queue &>().template push<U>(std::declval<Elem &&>()))>>
: std::true_type
{
};

template <typename Queue, typename Elem, typename U, typename = void>
struct can_pop_as : std::false_type
{
};
template <typename Queue, typename Elem, typename U>
struct can_pop_as<
  Queue, Elem, U,
  std::void_t<decltype(std::declval<Queue &>().template pop<U>(std::declval<Elem &>()))>>
: std::true_type
{
};
}  // namespace

TEST(LockFreeQueue, push_is_rejected_for_types_only_convertible_from_an_rvalue)
{
  // push() takes a const U &, so a type that converts only as an rvalue cannot be pushed
  static_assert(!can_push<LockFreeSPSCQueue<int, 10>, OnlyRvalueConvertible>::value);
  static_assert(!can_push<LockFreeMPMCQueue<int, 10>, OnlyRvalueConvertible>::value);
  SUCCEED();
}

TEST(LockFreePooledSPSCQueue, push_and_pop_require_nothrow_move_assignment)
{
  // A throwing move assignment would lose the slot from the pool
  static_assert(can_push_rvalue<LockFreePooledSPSCQueue<int, 2>, int>::value);
  static_assert(can_pop<LockFreePooledSPSCQueue<int, 2>, int>::value);
  static_assert(!can_push_rvalue<LockFreePooledSPSCQueue<ThrowingMove, 2>, ThrowingMove>::value);
  static_assert(!can_pop<LockFreePooledSPSCQueue<ThrowingMove, 2>, ThrowingMove>::value);
  SUCCEED();
}

TEST(LockFreePooledSPSCQueue, explicit_template_argument_does_not_bypass_nothrow_requirement)
{
  using Queue = LockFreePooledSPSCQueue<ThrowingMove, 2>;
  static_assert(!can_push_rvalue_as<Queue, ThrowingMove, int>::value);
  static_assert(!can_pop_as<Queue, ThrowingMove, int>::value);
  SUCCEED();
}

TEST(LockFreePooledSPSCQueue, dynamic_capacity_push_pop_and_recycling)
{
  LockFreePooledSPSCQueue<std::unique_ptr<int>> queue(3);
  EXPECT_EQ(3u, queue.capacity());
  EXPECT_TRUE(queue.empty());
  EXPECT_EQ(0u, queue.size());
  EXPECT_EQ(3u, queue.write_available());

  for (int round = 0; round < 3; ++round) {
    for (int i = 0; i < 3; ++i) {
      ASSERT_TRUE(queue.push(std::make_unique<int>(10 * round + i)));
      EXPECT_EQ(static_cast<std::size_t>(i + 1), queue.size());
      EXPECT_EQ(static_cast<std::size_t>(2 - i), queue.write_available());
    }
    EXPECT_FALSE(queue.push(std::make_unique<int>(99))) << "Pool should be exhausted";
    for (int i = 0; i < 3; ++i) {
      std::unique_ptr<int> out;
      ASSERT_TRUE(queue.pop(out));
      ASSERT_NE(nullptr, out);
      EXPECT_EQ(10 * round + i, *out) << "FIFO order must be kept";
    }
    EXPECT_TRUE(queue.empty());
    EXPECT_EQ(3u, queue.write_available());
  }
}

TEST(LockFreePooledSPSCQueue, dynamic_capacity_zero_throws)
{
  EXPECT_THROW((LockFreePooledSPSCQueue<int>(0)), std::invalid_argument);
  EXPECT_THROW((LockFreePooledSPSCQueue<int>(0, 42)), std::invalid_argument);
}

TEST(LockFreePooledSPSCQueue, initial_value_preallocates_all_slots)
{
  std::vector<double> prototype(16, 1.5);

  LockFreePooledSPSCQueue<std::vector<double>, 3> static_queue(prototype);
  EXPECT_EQ(3u, static_queue.capacity());
  for (std::size_t i = 0; i < 3; ++i) {
    ASSERT_TRUE(static_queue.produce([i](std::vector<double> & slot) {
      EXPECT_EQ(16u, slot.size());
      EXPECT_GE(slot.capacity(), 16u);
      slot[0] = static_cast<double>(i);
    }));
  }
  for (std::size_t i = 0; i < 3; ++i) {
    ASSERT_TRUE(static_queue.consume([i](std::vector<double> & slot) {
      EXPECT_DOUBLE_EQ(static_cast<double>(i), slot[0]);
      EXPECT_DOUBLE_EQ(1.5, slot[15]);
    }));
  }

  LockFreePooledSPSCQueue<std::vector<double>> dynamic_queue(4, prototype);
  EXPECT_EQ(4u, dynamic_queue.capacity());
  for (std::size_t i = 0; i < 4; ++i) {
    ASSERT_TRUE(dynamic_queue.produce([i](std::vector<double> & slot) {
      EXPECT_EQ(16u, slot.size());
      EXPECT_GE(slot.capacity(), 16u);
      slot[0] = static_cast<double>(i + 10);
    }));
  }
  for (std::size_t i = 0; i < 4; ++i) {
    ASSERT_TRUE(dynamic_queue.consume([i](std::vector<double> & slot) {
      EXPECT_DOUBLE_EQ(static_cast<double>(i + 10), slot[0]);
      EXPECT_DOUBLE_EQ(1.5, slot[15]);
    }));
  }
}

TEST(LockFreePooledSPSCQueue, dynamic_capacity_producer_and_consumer_threads)
{
  LockFreePooledSPSCQueue<std::unique_ptr<int>> queue(8);
  constexpr int count = 100000;
  std::thread producer([&]() {
    for (int i = 0; i < count; ++i) {
      while (!queue.push(std::make_unique<int>(i))) {
        std::this_thread::yield();
      }
    }
  });
  int expected = 0;
  while (expected < count) {
    std::unique_ptr<int> out;
    if (queue.pop(out)) {
      EXPECT_EQ(expected, *out) << "FIFO order must be kept";
      ++expected;
    }
  }
  producer.join();
}
