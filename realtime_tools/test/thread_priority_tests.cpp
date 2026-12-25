// Copyright (c) 2024, Lennart Nachtigall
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

// Author: Lennart Nachtigall

#include <gmock/gmock.h>
#include <cerrno>
#include <cstring>
#include <string>
#include <thread>

#include <realtime_tools/realtime_helpers.hpp>

#include "../src/affinity_message.hpp"

TEST(thread_priority, affinity_message_describes_known_errors)
{
  using realtime_tools::detail::affinity_message;
  EXPECT_THAT(affinity_message(EFAULT), testing::HasSubstr("invalid cpuset"));
  EXPECT_THAT(affinity_message(ESRCH), testing::HasSubstr("invalid or not found"));
  EXPECT_THAT(affinity_message(EPERM), testing::HasSubstr("insufficient privileges"));
}

TEST(thread_priority, affinity_message_uses_pthread_result)
{
  const int saved_errno = errno;
  errno = EPERM;
  const auto invalid = realtime_tools::detail::affinity_message(EINVAL);
  errno = 0;
  const auto fallback = realtime_tools::detail::affinity_message(EIO);
  errno = saved_errno;

  EXPECT_THAT(invalid, testing::HasSubstr("invalid cpu core"));
  EXPECT_THAT(fallback, testing::HasSubstr(std::strerror(EIO)));
}

TEST(thread_priority, get_core_count)
{
  const auto count = realtime_tools::get_number_of_available_processors();

  EXPECT_EQ(count, std::thread::hardware_concurrency());
}

TEST(thread_priority, set_thread_affinity_valid)
{
  // create a basic thread for the test
  std::thread t([]() { std::this_thread::sleep_for(std::chrono::milliseconds(100)); });
  // We should always have at least one core
  EXPECT_TRUE(realtime_tools::set_thread_affinity(t.native_handle(), 0).first);
  t.join();
}

TEST(thread_priority, set_thread_affinity_invalid_too_many_cores)
{
  // create a basic thread for the test
  std::thread t([]() { std::this_thread::sleep_for(std::chrono::milliseconds(100)); });
  const int count = static_cast<int>(realtime_tools::get_number_of_available_processors());
  // We should always have at least one core
  EXPECT_FALSE(realtime_tools::set_thread_affinity(t.native_handle(), count + 10).first);
  EXPECT_FALSE(realtime_tools::set_thread_affinity(t.native_handle(), {0, 1, count + 2}).first);
  EXPECT_FALSE(realtime_tools::set_thread_affinity(t.native_handle(), {0, -1, 2}).first);
  EXPECT_FALSE(realtime_tools::set_thread_affinity(t.native_handle(), {0, 3, -1}).first);
  EXPECT_FALSE(
    realtime_tools::set_thread_affinity(t.native_handle(), std::vector<int>({-1})).first);
  t.join();
}

TEST(thread_priority, set_current_thread_affinity_invalid_too_many_cores)
{
  const int count = static_cast<int>(realtime_tools::get_number_of_available_processors());
  // We should always have at least one core
  EXPECT_FALSE(realtime_tools::set_current_thread_affinity(count + 10).first);
  EXPECT_FALSE(realtime_tools::set_current_thread_affinity(std::vector<int>({count + 10})).first);
  EXPECT_FALSE(realtime_tools::set_current_thread_affinity({0, count + 10}).first);
  EXPECT_FALSE(realtime_tools::set_current_thread_affinity({0, -1}).first);
  EXPECT_FALSE(realtime_tools::set_current_thread_affinity(std::vector<int>({-1})).first);
}

TEST(thread_priority, set_thread_affinity_valid_reset)
{
  // create a basic thread for the test
  std::thread t([]() { std::this_thread::sleep_for(std::chrono::milliseconds(100)); });
  // Reset core affinity
  EXPECT_TRUE(realtime_tools::set_thread_affinity(t.native_handle(), -1).first);
  EXPECT_TRUE(realtime_tools::set_thread_affinity(t.native_handle(), {}).first);
  t.join();
}

TEST(thread_priority, set_current_thread_affinity_valid_reset)
{
  // Reset core affinity
  EXPECT_TRUE(realtime_tools::set_current_thread_affinity(-1).first);
  EXPECT_TRUE(realtime_tools::set_current_thread_affinity({}).first);
}

TEST(thread_priority, set_current_thread_affinity_valid)
{
  // We should always have at least one core
  EXPECT_TRUE(realtime_tools::set_current_thread_affinity(0).first);
  const int count = static_cast<int>(realtime_tools::get_number_of_available_processors());
  EXPECT_TRUE(realtime_tools::set_current_thread_affinity({0, count - 1}).first);
}

TEST(thread_priority, parse_cpu_list)
{
  using realtime_tools::parse_cpu_list;
  EXPECT_THAT(parse_cpu_list(""), ::testing::IsEmpty());
  EXPECT_THAT(parse_cpu_list("(null)"), ::testing::IsEmpty());
  EXPECT_THAT(parse_cpu_list("3"), ::testing::ElementsAre(3));
  EXPECT_THAT(parse_cpu_list("0-3,8,10-11\n"), ::testing::ElementsAre(0, 1, 2, 3, 8, 10, 11));
  EXPECT_THAT(parse_cpu_list("2-3,3,1"), ::testing::ElementsAre(1, 2, 3));
  EXPECT_THAT(parse_cpu_list("a,4-,-2,5"), ::testing::ElementsAre(5));
}

TEST(thread_priority, get_isolated_cpus_are_online)
{
  const auto number_of_cores = realtime_tools::get_number_of_available_processors();
  for (const int cpu : realtime_tools::get_isolated_cpus()) {
    EXPECT_GE(cpu, 0);
    EXPECT_LT(cpu, number_of_cores);
  }
}

TEST(thread_priority, check_realtime_cpu_affinity_without_isolated_cpus)
{
  const auto result = realtime_tools::check_realtime_cpu_affinity({0, 1}, {}, false);
  EXPECT_TRUE(result.first);
  EXPECT_TRUE(result.second.empty());
  EXPECT_TRUE(realtime_tools::check_realtime_cpu_affinity({}, {}, false).first);
}

TEST(thread_priority, check_realtime_cpu_affinity_with_isolated_cpus)
{
  using realtime_tools::check_realtime_cpu_affinity;
  const std::vector<int> isolated = {2, 3};

  auto result = check_realtime_cpu_affinity({2, 3}, isolated, false);
  EXPECT_TRUE(result.first);
  EXPECT_TRUE(result.second.empty());

  result = check_realtime_cpu_affinity({1, 3}, isolated, false);
  EXPECT_FALSE(result.first);
  EXPECT_THAT(result.second, ::testing::HasSubstr("non real-time cores [1]"));
  EXPECT_THAT(result.second, ::testing::HasSubstr("[2, 3]"));

  result = check_realtime_cpu_affinity({}, isolated, false);
  EXPECT_FALSE(result.first);
  EXPECT_THAT(result.second, ::testing::HasSubstr("not pinned"));

  result = check_realtime_cpu_affinity({1, 3}, isolated, true);
  EXPECT_TRUE(result.first);
  EXPECT_THAT(result.second, ::testing::HasSubstr("NOT guaranteed"));
}
