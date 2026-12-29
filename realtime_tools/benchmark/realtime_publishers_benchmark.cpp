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

/* Compares RealtimePublisher's default locking mode with its wait-free mode
 * (QueueCapacity > 0) when the realtime thread publishes at a fixed rate, as a controller would.
 *
 * Reported counters:
 * - push_ns_{p50,p99,max}: duration of successful try_publish() calls on the producer.
 * - drop_percent: share of calls that returned false.
 * - lost: accepted messages that never reached publish(), even after the drain; > 0 indicates a
 *   bug.
 * - delivery_us_{p50,p99,max}: time from the push until the publisher thread calls publish().
 * - consumer_cpu_percent: CPU time used by threads other than the producer, relative to wall time.
 *
 * By default the results are printed as one comparison table per message type and rate. Pass
 * --benchmark_format=console|json|csv to get Google Benchmark's standard output instead.
 *
 * Thread placement flags (all off by default):
 * - --producer_cpu=N: pin the realtime producer thread to CPU N.
 * - --publisher_cpu=N: pin the publisher thread of either mode to CPU N.
 * - --rt_priority=P: run the producer with SCHED_FIFO priority P. Publisher threads keep the
 *   default scheduling.
 *
 * To reduce noise, isolate two cores that are not hyperthread siblings and pin one thread to each,
 * e.g. `--producer_cpu=10 --publisher_cpu=11 --rt_priority=80`. Isolated cores are not load
 * balanced, so pin each thread rather than the whole process. See also
 * https://google.github.io/benchmark/reducing_variance.html
 */

#include <benchmark/benchmark.h>
#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <test_msgs/msg/basic_types.hpp>
#include <test_msgs/msg/unbounded_sequences.hpp>

#include <realtime_tools/realtime_helpers.hpp>
#include <realtime_tools/realtime_publisher.hpp>

namespace
{
using Clock = std::chrono::steady_clock;

constexpr std::chrono::seconds kRunDuration{2};
constexpr std::chrono::milliseconds kDrainTimeout{500};
// DynamicSizeMsg mimics a sensor_msgs/JointState with this many joints.
constexpr std::size_t kNumJoints = 20;
// QueueCapacity used for the wait-free mode benchmarks.
constexpr std::size_t kQueueCapacity = 2;
// Library default poll interval; it is the same for every message type.
constexpr int64_t kDefaultPollUs =
  std::chrono::duration_cast<std::chrono::microseconds>(
    realtime_tools::RealtimePublisher<test_msgs::msg::BasicTypes>::kDefaultSleepPollDuration)
    .count();

// Number of messages published at rate_hz over kRunDuration.
int64_t messages_per_run(int64_t rate_hz)
{
  return static_cast<int64_t>(
    static_cast<double>(rate_hz) * std::chrono::duration<double>(kRunDuration).count());
}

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

// Set from the thread placement flags; see the file comment.
struct ThreadConfig
{
  int producer_cpu = -1;
  int publisher_cpu = -1;
  int rt_priority = 0;
};

/* Pins the calling thread to `cpu` (any CPU if negative) and sets SCHED_FIFO `priority` (default
 * scheduling if 0). Threads created afterwards inherit both. Settings that no flag in `config`
 * asked for are left alone, so external taskset/chrt still apply. Returns an error message on
 * failure.
 */
std::optional<std::string> configure_current_thread(
  const ThreadConfig & config, int cpu, int priority)
{
  if (config.producer_cpu >= 0 || config.publisher_cpu >= 0) {
    const auto [ok, error] = realtime_tools::set_current_thread_affinity(
      cpu >= 0 ? std::vector<int>{cpu} : std::vector<int>{});
    if (!ok) {
      return error;
    }
  }
  if (config.rt_priority > 0) {
    if (priority > 0) {
      if (!realtime_tools::configure_sched_fifo(priority)) {
        return "Failed to set SCHED_FIFO priority " + std::to_string(priority);
      }
    } else {
      const sched_param param{};
      if (pthread_setschedparam(pthread_self(), SCHED_OTHER, &param) != 0) {
        return "Failed to reset the scheduling policy to SCHED_OTHER";
      }
    }
  }
  return std::nullopt;
}

// Message with only fixed-size fields, so copies do not allocate.
struct FixedSizeMsg
{
  using Type = test_msgs::msg::BasicTypes;
  static constexpr const char * name = "FixedSize";
  static Type make() { return Type{}; }
  static void set_seq(Type & msg, uint64_t seq) { msg.uint64_value = seq; }
  static uint64_t get_seq(const Type & msg) { return msg.uint64_value; }
};

// Message shaped like a JointState: a name per joint (each longer than the small-string buffer, so
// each is its own allocation) and position, velocity and effort values. Copies into a reused
// message keep its capacity, but RealtimePublisher copies into a fresh message on its publisher
// thread, which allocates while holding the lock.
struct DynamicSizeMsg
{
  using Type = test_msgs::msg::UnboundedSequences;
  static constexpr const char * name = "DynamicSize";
  static Type make()
  {
    Type msg;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      msg.string_values.push_back("robot_arm_joint_" + std::to_string(i) + "_position");
    }
    msg.float64_values.resize(3 * kNumJoints, 1.0);
    msg.uint64_values.resize(1);
    return msg;
  }
  static void set_seq(Type & msg, uint64_t seq) { msg.uint64_values[0] = seq; }
  static uint64_t get_seq(const Type & msg) { return msg.uint64_values[0]; }
};

// Records when each message reaches publish(). The publisher thread writes delivered_ns_; it is
// only read after that thread has been joined.
template <class Msg>
class BenchmarkPublisher
{
public:
  explicit BenchmarkPublisher(std::size_t capacity) : delivered_ns_(capacity, -1) {}

  void publish(const typename Msg::Type & msg)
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
void run_fixed_rate(
  benchmark::State & state, const ThreadConfig & config, MakeRtPub make_rt_pub, Push push)
{
  const auto rate_hz = state.range(0);
  const auto period = std::chrono::nanoseconds(1'000'000'000 / rate_hz);
  // Warm-up runs (--benchmark_min_warmup_time) ignore Iterations() and grow the count each round.
  // Skipping ends the warm-up; its results are not reported.
  if (state.max_iterations != messages_per_run(rate_hz)) {
    state.SkipWithError("Only the fixed Iterations() count is supported; warm-up stopped");
    return;
  }
  const auto num_msgs = static_cast<std::size_t>(state.max_iterations);

  auto pub = std::make_shared<BenchmarkPublisher<Msg>>(num_msgs);
  std::vector<int64_t> pushed_ns(num_msgs, -1);
  std::vector<double> push_ns;
  push_ns.reserve(num_msgs);
  uint64_t attempts = 0;
  uint64_t accepted = 0;
  int64_t consumer_cpu_ns = 0;
  int64_t wall_ns = 0;

  {
    /* Both publishers start their thread in their constructor. New threads copy their creator's
     * CPU affinity and scheduling policy, so this thread first takes the publisher settings,
     * creates the realtime publisher, then switches to the producer settings. The publisher
     * thread is therefore pinned before it publishes anything.
     */
    if (const auto error = configure_current_thread(config, config.publisher_cpu, 0)) {
      state.SkipWithError(error->c_str());
      return;
    }
    auto rt_pub = make_rt_pub(pub);
    if (
      const auto error =
        configure_current_thread(config, config.producer_cpu, config.rt_priority)) {
      state.SkipWithError(error->c_str());
      return;
    }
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
void benchmark_realtime_publisher(benchmark::State & state, const ThreadConfig & config)
{
  using MsgT = typename Msg::Type;
  run_fixed_rate<Msg>(
    state, config,
    [](std::shared_ptr<BenchmarkPublisher<Msg>> pub) {
      return std::make_unique<
        realtime_tools::detail::RealtimePublisherImpl<MsgT, 0, BenchmarkPublisher<Msg>>>(pub);
    },
    [](auto & rt_pub, const MsgT & msg) { return rt_pub.try_publish(msg); });
}

template <class Msg>
void benchmark_wait_free_realtime_publisher(benchmark::State & state, const ThreadConfig & config)
{
  using MsgT = typename Msg::Type;
  const auto poll = std::chrono::microseconds(state.range(1));
  run_fixed_rate<Msg>(
    state, config,
    [poll](std::shared_ptr<BenchmarkPublisher<Msg>> pub) {
      return std::make_unique<realtime_tools::detail::RealtimePublisherImpl<
        MsgT, kQueueCapacity, BenchmarkPublisher<Msg>>>(pub, poll);
    },
    [](auto & rt_pub, const MsgT & msg) { return rt_pub.try_publish(msg); });
}

template <class Msg>
void register_benchmarks(const ThreadConfig & config)
{
  const std::vector<int64_t> rates_hz = {1'000, 10'000};
  // Always includes the library default.
  const std::set<int64_t> polls_us = {1, 10, 100, kDefaultPollUs};

  for (const auto rate : rates_hz) {
    const auto iterations = messages_per_run(rate);
    benchmark::RegisterBenchmark(
      (std::string("RealtimePublisher/") + Msg::name).c_str(), benchmark_realtime_publisher<Msg>,
      config)
      ->ArgNames({"rate_hz"})
      ->Args({rate})
      ->Iterations(iterations)
      ->UseManualTime()
      ->Unit(benchmark::kNanosecond);

    for (const auto poll : polls_us) {
      benchmark::RegisterBenchmark(
        (std::string("RealtimePublisherWaitFree/") + Msg::name).c_str(),
        benchmark_wait_free_realtime_publisher<Msg>, config)
        ->ArgNames({"rate_hz", "poll_us"})
        ->Args({rate, poll})
        ->Iterations(iterations)
        ->UseManualTime()
        ->Unit(benchmark::kNanosecond);
    }
  }
}

// Value of `key` in benchmark args such as "rate_hz:1000/poll_us:10", or -1 if absent.
int64_t arg_value(const std::string & args, const std::string & key)
{
  const auto pos = args.find(key + ":");
  return pos == std::string::npos ? -1 : std::stoll(args.substr(pos + key.size() + 1));
}

/* Prints one table per message type and rate, with RealtimePublisher as the baseline row. With
 * --benchmark_repetitions, each row shows the median.
 */
class ComparisonReporter : public benchmark::ConsoleReporter
{
public:
  void ReportRuns(const std::vector<Run> & reports) override
  {
    for (const auto & run : reports) {
      const bool wanted = run.repetitions > 1
                            ? run.run_type == Run::RT_Aggregate && run.aggregate_name == "median"
                            : run.run_type == Run::RT_Iteration;
      if (wanted) {
        print_row(run);
      }
    }
  }

  void Finalize() override
  {
    GetOutputStream()
      << "\n"
         "push: realtime-thread publish call (ns).\n"
         "delivery: push until publish() on the publisher thread (us).\n"
         "drop %: pushes the publisher rejected (returned false) because it was busy or full.\n"
         "lost: messages accepted by the publisher that never reached publish(); > 0 indicates "
         "a bug.\n"
         "bg CPU: CPU time of non-producer threads relative to wall time.\n";
  }

private:
  struct Column
  {
    std::string_view title;
    std::string_view counter;
    int precision;  // -1 picks precision from magnitude.
  };

  static constexpr int kLabelWidth = 31;
  static constexpr int kValueWidth = 11;
  // Max values are left out: they are dominated by single outliers and vary across machines.
  static constexpr Column kColumns[] = {
    {"push p50", "push_ns_p50", 0},          {"push p99", "push_ns_p99", 0},
    {"deliv p50", "delivery_us_p50", -1},    {"deliv p99", "delivery_us_p99", -1},
    {"drop %", "drop_percent", 3},           {"lost", "lost", 0},
    {"bg CPU %", "consumer_cpu_percent", 1},
  };

  static std::string format_value(double value, int precision)
  {
    if (std::isnan(value)) {
      return "-";
    }
    if (precision < 0) {
      const double magnitude = std::abs(value);
      precision = (magnitude >= 100.0 || value == 0.0) ? 0 : (magnitude >= 10.0 ? 1 : 2);
    }
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(precision) << value;
    return ss.str();
  }

  static double counter(const Run & run, std::string_view name)
  {
    const auto it = run.counters.find(std::string(name));
    return it == run.counters.end() ? std::numeric_limits<double>::quiet_NaN() : it->second.value;
  }

  void print_header(const std::string & msg, int64_t rate)
  {
    auto & out = GetOutputStream();
    out << "\n"
        << msg << " message @ " << rate << " Hz (push: ns, delivery: us)\n"
        << std::left << std::setw(kLabelWidth) << "publisher" << std::right;
    for (const auto & column : kColumns) {
      out << std::setw(kValueWidth) << column.title;
    }
    out << std::setw(kValueWidth + 6) << "p99 push vs RT" << "\n"
        << std::string(kLabelWidth + kValueWidth * (std::size(kColumns) + 1) + 6, '-') << "\n";
  }

  void print_row(const Run & run)
  {
    // function_name is "<Publisher>/<Msg>"; see register_benchmarks().
    const auto & name = run.run_name.function_name;
    const auto slash = name.find('/');
    const auto impl = name.substr(0, slash);
    const auto msg = name.substr(slash + 1);
    const auto rate = arg_value(run.run_name.args, "rate_hz");

    const auto group = msg + "/" + std::to_string(rate);
    if (group != group_) {
      group_ = group;
      baseline_push_p99_ = std::numeric_limits<double>::quiet_NaN();
      print_header(msg, rate);
    }

    const bool is_baseline = impl == "RealtimePublisher";
    const auto push_p99 = counter(run, "push_ns_p99");
    std::string label = impl;
    std::string comparison = "baseline";
    if (is_baseline) {
      baseline_push_p99_ = push_p99;
    } else {
      const auto poll_us = arg_value(run.run_name.args, "poll_us");
      label = "WaitFree poll=" + std::to_string(poll_us) + "us";
      if (poll_us == kDefaultPollUs) {
        label += " (default)";
      }
      if (!std::isnan(baseline_push_p99_) && push_p99 > 0.0) {
        const double speedup = baseline_push_p99_ / push_p99;
        comparison = speedup >= 1.0 ? format_value(speedup, 1) + "x faster"
                                    : format_value(1.0 / speedup, 1) + "x slower";
      } else {
        comparison = "-";
      }
    }

    auto & out = GetOutputStream();
    out << std::left << std::setw(kLabelWidth) << label << std::right;
    for (const auto & column : kColumns) {
      out << std::setw(kValueWidth) << format_value(counter(run, column.counter), column.precision);
    }
    out << std::setw(kValueWidth + 6) << comparison << std::endl;
  }

  std::string group_;
  double baseline_push_p99_ = std::numeric_limits<double>::quiet_NaN();
};
}  // namespace

int main(int argc, char ** argv)
{
  // An explicit --benchmark_format selects Google Benchmark's own reporters.
  const bool explicit_format = std::any_of(argv + 1, argv + argc, [](const char * arg) {
    return std::string(arg).rfind("--benchmark_format", 0) == 0;
  });

  benchmark::Initialize(&argc, argv);
  ThreadConfig config;
  try {
    // Initialize() leaves flags it does not know in argv; take ours out of them.
    int kept = 1;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      const auto parse = [&arg](const std::string & name, int & value) {
        const auto prefix = "--" + name + "=";
        if (arg.rfind(prefix, 0) != 0) {
          return false;
        }
        value = std::stoi(arg.substr(prefix.size()));
        return true;
      };
      if (
        !parse("producer_cpu", config.producer_cpu) &&
        !parse("publisher_cpu", config.publisher_cpu) &&
        !parse("rt_priority", config.rt_priority)) {
        argv[kept] = argv[i];
        ++kept;
      }
    }
    argc = kept;
  } catch (const std::exception &) {
    std::cerr << "error: --producer_cpu, --publisher_cpu and --rt_priority take an integer\n";
    return 1;
  }
  if (benchmark::ReportUnrecognizedArguments(argc, argv)) {
    return 1;
  }

  // Fail early on CPUs or priorities this system or container does not allow.
  for (const auto & [cpu, priority] :
       {std::pair{config.publisher_cpu, 0}, std::pair{config.producer_cpu, config.rt_priority}}) {
    if (const auto error = configure_current_thread(config, cpu, priority)) {
      std::cerr << "error: " << *error << "\n";
      return 1;
    }
  }
  register_benchmarks<FixedSizeMsg>(config);
  register_benchmarks<DynamicSizeMsg>(config);

  const auto describe = [](int cpu) { return cpu >= 0 ? std::to_string(cpu) : "any"; };
  benchmark::AddCustomContext("producer_cpu", describe(config.producer_cpu));
  benchmark::AddCustomContext("publisher_cpu", describe(config.publisher_cpu));
  benchmark::AddCustomContext(
    "producer_sched",
    config.rt_priority > 0 ? "SCHED_FIFO " + std::to_string(config.rt_priority) : "unchanged");
  if (explicit_format) {
    benchmark::RunSpecifiedBenchmarks();
  } else {
    ComparisonReporter reporter;
    benchmark::RunSpecifiedBenchmarks(&reporter);
  }
  benchmark::Shutdown();
  return 0;
}
