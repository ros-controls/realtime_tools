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

/* Compares RealtimePublisher and WaitFreeRealtimePublisher when the realtime thread publishes at a
 * fixed rate, as a controller would.
 *
 * Reported counters:
 * - push_ns_{p50,p99,max}: duration of successful try_publish()/push() calls on the producer.
 * - drop_percent: share of calls that returned false.
 * - delivery_us_{p50,p99,max}: time from the push until the publisher thread calls publish().
 * - consumer_cpu_percent: CPU time used by threads other than the producer, relative to wall time.
 *
 * To reduce noise, isolate a few cores, pin the process to them (e.g. `taskset -c 2,3`) and run the
 * producer with realtime priority (e.g. `chrt -f 80`). See also
 * https://google.github.io/benchmark/reducing_variance.html
 */

#include <benchmark/benchmark.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <test_msgs/msg/basic_types.hpp>
#include <test_msgs/msg/unbounded_sequences.hpp>

#include <realtime_tools/realtime_publisher.hpp>
#include <realtime_tools/utils/publisher_interface.hpp>
#include <realtime_tools/wait_free_realtime_publisher.hpp>

namespace
{
using Clock = std::chrono::steady_clock;

constexpr std::chrono::seconds kRunDuration{2};
constexpr std::chrono::milliseconds kDrainTimeout{500};
// Comparable in size to a JointState with ~20 joints.
constexpr std::size_t kPayloadSize = 64;

int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch())
    .count();
}

int64_t cpu_time_ns(clockid_t clock)
{
  timespec ts{};
  clock_gettime(clock, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1'000'000'000 + ts.tv_nsec;
}

// Small message without heap-allocated fields.
struct SmallMsg
{
  using Type = test_msgs::msg::BasicTypes;
  static constexpr const char * name = "Small";
  static Type make() { return Type{}; }
  static void set_seq(Type & msg, uint64_t seq) { msg.uint64_value = seq; }
  static uint64_t get_seq(const Type & msg) { return msg.uint64_value; }
};

// Message with vectors, so every copy into the publisher allocates.
struct PayloadMsg
{
  using Type = test_msgs::msg::UnboundedSequences;
  static constexpr const char * name = "Payload";
  static Type make()
  {
    Type msg;
    msg.float64_values.resize(kPayloadSize, 1.0);
    msg.uint64_values.resize(1);
    return msg;
  }
  static void set_seq(Type & msg, uint64_t seq) { msg.uint64_values[0] = seq; }
  static uint64_t get_seq(const Type & msg) { return msg.uint64_values[0]; }
};

// Records when each message reaches publish(). The publisher thread writes delivered_ns_; it is
// only read after that thread has been joined.
template <class Msg>
class BenchmarkPublisher : public realtime_tools::utils::PublisherInterface<typename Msg::Type>
{
public:
  explicit BenchmarkPublisher(std::size_t capacity) : delivered_ns_(capacity, -1) {}

  void publish(const typename Msg::Type & msg) override
  {
    const auto seq = Msg::get_seq(msg);
    if (seq < delivered_ns_.size()) {
      delivered_ns_[seq] = now_ns();
    }
    count_.fetch_add(1, std::memory_order_relaxed);
  }

  uint64_t count() const { return count_.load(std::memory_order_relaxed); }
  const std::vector<int64_t> & delivered_ns() const { return delivered_ns_; }

private:
  std::vector<int64_t> delivered_ns_;
  std::atomic<uint64_t> count_{0};
};

void set_percentiles(
  benchmark::State & state, const std::string & prefix, std::vector<double> samples)
{
  if (samples.empty()) {
    return;
  }
  std::sort(samples.begin(), samples.end());
  const auto at = [&samples](double q) {
    return samples[static_cast<std::size_t>(q * static_cast<double>(samples.size() - 1))];
  };
  state.counters[prefix + "_p50"] = at(0.50);
  state.counters[prefix + "_p99"] = at(0.99);
  state.counters[prefix + "_max"] = samples.back();
}

/* Publishes at rate_hz for kRunDuration. make_rt_pub creates and starts the realtime publisher;
 * push(rt_pub, msg) wraps its non-blocking publish call. The realtime publisher is destroyed
 * (joining its thread) before results are read.
 */
template <class Msg, class MakeRtPub, class Push>
void run_fixed_rate(benchmark::State & state, MakeRtPub make_rt_pub, Push push)
{
  const auto rate_hz = state.range(0);
  const auto period = std::chrono::nanoseconds(1'000'000'000 / rate_hz);
  const auto num_msgs = static_cast<std::size_t>(rate_hz * kRunDuration.count());

  auto pub = std::make_shared<BenchmarkPublisher<Msg>>(num_msgs);
  std::vector<int64_t> pushed_ns(num_msgs, -1);
  std::vector<double> push_ns;
  push_ns.reserve(num_msgs);
  uint64_t attempts = 0;
  uint64_t accepted = 0;
  int64_t consumer_cpu_ns = 0;
  int64_t wall_ns = 0;

  {
    auto rt_pub = make_rt_pub(pub);
    auto msg = Msg::make();

    const auto proc_cpu_start = cpu_time_ns(CLOCK_PROCESS_CPUTIME_ID);
    const auto thread_cpu_start = cpu_time_ns(CLOCK_THREAD_CPUTIME_ID);
    const auto wall_start = now_ns();
    auto next_wakeup = Clock::now();

    for (auto _ : state) {
      const auto seq = attempts++;
      Msg::set_seq(msg, seq);
      // Written before the push so the publisher thread sees it after the queue/lock handoff.
      pushed_ns[seq] = now_ns();

      const auto start = Clock::now();
      const bool ok = push(*rt_pub, msg);
      const auto elapsed = std::chrono::duration<double>(Clock::now() - start);
      state.SetIterationTime(elapsed.count());

      if (ok) {
        ++accepted;
        push_ns.push_back(elapsed.count() * 1e9);
      } else {
        pushed_ns[seq] = -1;
      }

      next_wakeup += period;
      std::this_thread::sleep_until(next_wakeup);
    }

    wall_ns = now_ns() - wall_start;
    consumer_cpu_ns = (cpu_time_ns(CLOCK_PROCESS_CPUTIME_ID) - proc_cpu_start) -
                      (cpu_time_ns(CLOCK_THREAD_CPUTIME_ID) - thread_cpu_start);

    // Let queued messages go out so they are not counted as lost.
    const auto drain_deadline = Clock::now() + kDrainTimeout;
    while (pub->count() < accepted && Clock::now() < drain_deadline) {
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
  }

  std::vector<double> delivery_us;
  delivery_us.reserve(accepted);
  for (std::size_t i = 0; i < attempts; ++i) {
    if (pushed_ns[i] >= 0 && pub->delivered_ns()[i] >= 0) {
      delivery_us.push_back(static_cast<double>(pub->delivered_ns()[i] - pushed_ns[i]) * 1e-3);
    }
  }

  set_percentiles(state, "push_ns", std::move(push_ns));
  set_percentiles(state, "delivery_us", std::move(delivery_us));
  state.counters["drop_percent"] =
    100.0 * static_cast<double>(attempts - accepted) / static_cast<double>(attempts);
  state.counters["lost"] = static_cast<double>(accepted - pub->count());
  state.counters["consumer_cpu_percent"] =
    100.0 * static_cast<double>(consumer_cpu_ns) / static_cast<double>(wall_ns);
}

template <class Msg>
void BM_RealtimePublisher(benchmark::State & state)
{
  using MsgT = typename Msg::Type;
  run_fixed_rate<Msg>(
    state,
    [](std::shared_ptr<BenchmarkPublisher<Msg>> pub) {
      return std::make_unique<realtime_tools::RealtimePublisher<MsgT>>(
        std::static_pointer_cast<realtime_tools::utils::PublisherInterface<MsgT>>(pub));
    },
    [](auto & rt_pub, const MsgT & msg) { return rt_pub.try_publish(msg); });
}

template <class Msg>
void BM_WaitFreeRealtimePublisher(benchmark::State & state)
{
  using MsgT = typename Msg::Type;
  const auto poll = std::chrono::microseconds(state.range(1));
  run_fixed_rate<Msg>(
    state,
    [poll](std::shared_ptr<BenchmarkPublisher<Msg>> pub) {
      auto rt_pub = std::make_unique<realtime_tools::WaitFreeRealtimePublisher<MsgT>>(
        std::static_pointer_cast<realtime_tools::utils::PublisherInterface<MsgT>>(pub), poll);
      // Default scheduling, like RealtimePublisher's thread.
      rt_pub->start();
      return rt_pub;
    },
    [](auto & rt_pub, const MsgT & msg) { return rt_pub.push(msg); });
}

template <class Msg>
void register_benchmarks()
{
  const std::vector<int64_t> rates_hz = {1'000, 10'000};
  const std::vector<int64_t> polls_us = {1, 10, 100};

  for (const auto rate : rates_hz) {
    const auto iterations = rate * kRunDuration.count();
    benchmark::RegisterBenchmark(
      (std::string("RealtimePublisher/") + Msg::name).c_str(), BM_RealtimePublisher<Msg>)
      ->ArgNames({"rate_hz"})
      ->Args({rate})
      ->Iterations(iterations)
      ->UseManualTime()
      ->Unit(benchmark::kNanosecond);

    for (const auto poll : polls_us) {
      benchmark::RegisterBenchmark(
        (std::string("WaitFreeRealtimePublisher/") + Msg::name).c_str(),
        BM_WaitFreeRealtimePublisher<Msg>)
        ->ArgNames({"rate_hz", "poll_us"})
        ->Args({rate, poll})
        ->Iterations(iterations)
        ->UseManualTime()
        ->Unit(benchmark::kNanosecond);
    }
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  register_benchmarks<SmallMsg>();
  register_benchmarks<PayloadMsg>();

  benchmark::Initialize(&argc, argv);
  if (benchmark::ReportUnrecognizedArguments(argc, argv)) {
    return 1;
  }
  benchmark::RunSpecifiedBenchmarks();
  benchmark::Shutdown();
  return 0;
}
