// Copyright 2024 PAL Robotics S.L.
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

#include <atomic>
#include <chrono>
#include <limits>
#include <memory>

#include "gmock/gmock.h"
#include "rclcpp/node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "test_async_function_handler.hpp"

namespace realtime_tools
{
TestAsyncFunctionHandler::TestAsyncFunctionHandler()
: state_(rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "test_async")),
  counter_(0),
  return_state_(return_type::OK)
{
  reset_counter(0);
}

void TestAsyncFunctionHandler::initialize(realtime_tools::AsyncFunctionHandlerParams params)
{
  params.trigger_predicate = [this]() {
    return (
      state_.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE &&
      handler_.get_last_return_value() != realtime_tools::return_type::DEACTIVATE);
  };
  handler_.init(
    std::bind(
      &TestAsyncFunctionHandler::update, this, std::placeholders::_1, std::placeholders::_2),
    params);
}

std::pair<bool, return_type> TestAsyncFunctionHandler::trigger()
{
  return handler_.trigger_async_callback(rclcpp::Time(0, 0), rclcpp::Duration(0, 0));
}

return_type TestAsyncFunctionHandler::update(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (counter_ == std::numeric_limits<int>::max()) {
    throw std::overflow_error("Counter reached maximum value");
  }
  // to simulate some work being done
  std::this_thread::sleep_for(std::chrono::microseconds(10));
  counter_++;
  return return_state_;
}
const rclcpp_lifecycle::State & TestAsyncFunctionHandler::get_state() const { return state_; }

int TestAsyncFunctionHandler::get_counter() const { return counter_; }
void TestAsyncFunctionHandler::activate()
{
  state_ =
    rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, state_.label());
}

void TestAsyncFunctionHandler::deactivate()
{
  state_ =
    rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, state_.label());
}
void TestAsyncFunctionHandler::reset_counter(int counter) { counter_ = counter; }

void TestAsyncFunctionHandler::set_return_state(return_type return_state)
{
  return_state_ = return_state;
}

}  // namespace realtime_tools
class AsyncFunctionHandlerTest : public ::testing::Test
{
public:
  static void SetUpTestCase() { rclcpp::init(0, nullptr); }

  static void TearDownTestCase() { rclcpp::shutdown(); }
};

TEST_F(AsyncFunctionHandlerTest, check_initialization)
{
  realtime_tools::TestAsyncFunctionHandler async_class;

  ASSERT_FALSE(async_class.get_handler().is_initialized());
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());

  // It should not be possible to initialize setting wrong functions
  ASSERT_THROW(async_class.get_handler().init(nullptr, nullptr), std::runtime_error);

  async_class.initialize();
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());

  // Once initialized, it should not be possible to initialize again
  async_class.get_handler().start_thread();
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  auto trigger_status = async_class.trigger();
  ASSERT_TRUE(trigger_status.first);
  ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  ASSERT_THROW(async_class.initialize(), std::runtime_error);
}

TEST_F(AsyncFunctionHandlerTest, check_triggering)
{
  realtime_tools::TestAsyncFunctionHandler async_class;

  ASSERT_FALSE(async_class.get_handler().is_initialized());
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  // It shouldn't be possible to trigger without initialization
  ASSERT_THROW(async_class.trigger(), std::runtime_error);

  async_class.initialize();
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  // It shouldn't be possible to trigger without starting the thread
  ASSERT_THROW(async_class.trigger(), std::runtime_error);
  async_class.get_handler().start_thread();
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  ASSERT_TRUE(async_class.get_handler().get_thread().joinable());
  ASSERT_TRUE(
    realtime_tools::set_thread_affinity(async_class.get_handler().get_thread().native_handle(), 0)
      .first);
  EXPECT_EQ(async_class.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  auto trigger_status = async_class.trigger();
  ASSERT_TRUE(trigger_status.first);
  ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  ASSERT_TRUE(async_class.get_handler().get_thread().joinable());
  ASSERT_TRUE(async_class.get_handler().is_trigger_cycle_in_progress());
  async_class.get_handler().wait_for_trigger_cycle_to_finish();
  async_class.get_handler().get_last_execution_time();
  ASSERT_FALSE(async_class.get_handler().is_trigger_cycle_in_progress());
  ASSERT_EQ(async_class.get_counter(), 1);

  // Trigger one more cycle
  trigger_status = async_class.trigger();
  ASSERT_TRUE(trigger_status.first);
  ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  async_class.get_handler().stop_thread();
  ASSERT_LE(async_class.get_counter(), 2);

  // now the async update should be preempted
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_TRUE(async_class.get_handler().is_stopped());
  async_class.get_handler().wait_for_trigger_cycle_to_finish();
}

TEST_F(AsyncFunctionHandlerTest, trigger_for_several_cycles)
{
  realtime_tools::TestAsyncFunctionHandler async_class;

  async_class.initialize();
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  async_class.get_handler().start_thread();
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  EXPECT_EQ(async_class.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  int missed_triggers = 0;
  const int total_cycles = 1e5;
  for (int i = 1; i < total_cycles; i++) {
    auto trigger_status = async_class.trigger();
    const auto retry_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!trigger_status.first && std::chrono::steady_clock::now() < retry_deadline) {
      missed_triggers++;
      std::this_thread::yield();
      trigger_status = async_class.trigger();
    }
    ASSERT_TRUE(trigger_status.first) << "The trigger kept failing for 1 s in cycle " << i;
    ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
    ASSERT_TRUE(async_class.get_handler().is_initialized());
    ASSERT_TRUE(async_class.get_handler().is_running());
    ASSERT_FALSE(async_class.get_handler().is_stopped());
    async_class.get_handler().wait_for_trigger_cycle_to_finish();
    ASSERT_FALSE(async_class.get_handler().is_trigger_cycle_in_progress());
    ASSERT_EQ(async_class.get_counter(), i);
  }
  RecordProperty("missed_triggers", missed_triggers);
  async_class.get_handler().stop_thread();

  // now the async update should be preempted
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_TRUE(async_class.get_handler().is_stopped());
}

TEST_F(AsyncFunctionHandlerTest, test_with_deactivate_and_activate_cycles)
{
  realtime_tools::TestAsyncFunctionHandler async_class;

  // Start with a deactivated state
  async_class.initialize();
  async_class.deactivate();
  ASSERT_THROW(async_class.trigger(), std::runtime_error)
    << "Should throw before starting a thread";
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  async_class.get_handler().start_thread();
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  EXPECT_EQ(async_class.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  // Now activate it and launch again
  async_class.activate();
  EXPECT_EQ(async_class.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  const int total_cycles = 100;
  for (int i = 1; i < total_cycles; i++) {
    const auto trigger_status = async_class.trigger();
    ASSERT_TRUE(trigger_status.first);
    ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
    ASSERT_TRUE(async_class.get_handler().is_trigger_cycle_in_progress());
    ASSERT_TRUE(async_class.get_handler().is_initialized());
    ASSERT_TRUE(async_class.get_handler().is_running());
    ASSERT_FALSE(async_class.get_handler().is_stopped());
    async_class.get_handler().wait_for_trigger_cycle_to_finish();
    ASSERT_FALSE(async_class.get_handler().is_trigger_cycle_in_progress());
    ASSERT_EQ(async_class.get_counter(), i);
    std::this_thread::sleep_for(std::chrono::microseconds(1));
  }

  // Now let's do one more trigger cycle and then change the state to deactivate, then it should end
  // the thread once the cycle is finished
  auto trigger_status = async_class.trigger();
  ASSERT_TRUE(trigger_status.first);
  ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
  async_class.deactivate();
  async_class.get_handler().wait_for_trigger_cycle_to_finish();
  for (int i = 0; i < 50; i++) {
    const auto trigger_status_deactivated = async_class.trigger();
    ASSERT_FALSE(trigger_status_deactivated.first);
    ASSERT_EQ(async_class.get_counter(), total_cycles)
      << "The trigger should fail for any state different than ACTIVE";
  }
  EXPECT_EQ(async_class.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());

  // Now let's test the case of activating it and then deactivating it when the thread is waiting
  // for a trigger to start new update cycle execution
  async_class.activate();

  EXPECT_EQ(async_class.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  trigger_status = async_class.trigger();
  ASSERT_TRUE(trigger_status.first);
  ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
  async_class.get_handler().wait_for_trigger_cycle_to_finish();
  async_class.deactivate();
  EXPECT_EQ(async_class.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  // Now they continue to wait until a new cycle is triggered or the preempt is called
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());

  // now the async update should be preempted
  async_class.get_handler().stop_thread();
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_TRUE(async_class.get_handler().is_stopped());
}

TEST_F(AsyncFunctionHandlerTest, check_triggering_with_different_return_state_and_predicate)
{
  realtime_tools::TestAsyncFunctionHandler async_class;
  async_class.initialize();
  ASSERT_FALSE(async_class.get_handler().get_thread().joinable());
  ASSERT_FALSE(
    realtime_tools::set_thread_affinity(async_class.get_handler().get_thread(), 0).first);
  async_class.get_handler().start_thread();
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  ASSERT_TRUE(async_class.get_handler().get_thread().joinable());
  ASSERT_TRUE(realtime_tools::set_thread_affinity(async_class.get_handler().get_thread(), 0).first);
  EXPECT_EQ(async_class.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  auto trigger_status = async_class.trigger();
  ASSERT_TRUE(trigger_status.first);
  ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  ASSERT_TRUE(async_class.get_handler().get_thread().joinable());
  ASSERT_TRUE(async_class.get_handler().is_trigger_cycle_in_progress());
  async_class.get_handler().wait_for_trigger_cycle_to_finish();
  async_class.get_handler().get_last_execution_time();
  ASSERT_EQ(async_class.get_handler().get_last_return_value(), realtime_tools::return_type::OK);
  ASSERT_FALSE(async_class.get_handler().is_trigger_cycle_in_progress());
  ASSERT_EQ(async_class.get_counter(), 1);

  // Trigger one more cycle to return FAILURE at the end of cycle,
  // so return from this cycle should be last cycle's return
  async_class.set_return_state(realtime_tools::return_type::FAILURE);
  trigger_status = async_class.trigger();
  ASSERT_TRUE(trigger_status.first);
  ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  ASSERT_TRUE(async_class.get_handler().is_trigger_cycle_in_progress());
  ASSERT_EQ(async_class.get_handler().get_last_return_value(), realtime_tools::return_type::OK);
  async_class.get_handler().wait_for_trigger_cycle_to_finish();
  ASSERT_FALSE(async_class.get_handler().is_trigger_cycle_in_progress());
  ASSERT_EQ(
    async_class.get_handler().get_last_return_value(), realtime_tools::return_type::FAILURE);
  ASSERT_LE(async_class.get_counter(), 2);

  // Trigger one more cycle to return DEACTIVATE at the end of cycle,
  async_class.set_return_state(realtime_tools::return_type::DEACTIVATE);
  trigger_status = async_class.trigger();
  ASSERT_TRUE(trigger_status.first);
  ASSERT_EQ(realtime_tools::return_type::FAILURE, trigger_status.second);
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  ASSERT_TRUE(async_class.get_handler().is_trigger_cycle_in_progress());
  ASSERT_EQ(
    async_class.get_handler().get_last_return_value(), realtime_tools::return_type::FAILURE);
  async_class.get_handler().wait_for_trigger_cycle_to_finish();
  ASSERT_FALSE(async_class.get_handler().is_trigger_cycle_in_progress());
  ASSERT_EQ(
    async_class.get_handler().get_last_return_value(), realtime_tools::return_type::DEACTIVATE);
  ASSERT_LE(async_class.get_counter(), 3);

  // Now the next trigger shouldn't happen as the predicate is set to DEACTIVATE
  trigger_status = async_class.trigger();
  ASSERT_FALSE(trigger_status.first) << "The trigger should fail as the predicate is DEACTIVATE";
  ASSERT_EQ(realtime_tools::return_type::DEACTIVATE, trigger_status.second);
  ASSERT_FALSE(async_class.get_handler().is_trigger_cycle_in_progress());

  async_class.get_handler().stop_thread();
  // now the async update should be preempted
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_TRUE(async_class.get_handler().is_stopped());
  async_class.get_handler().wait_for_trigger_cycle_to_finish();
}

TEST_F(AsyncFunctionHandlerTest, check_exception_handling)
{
  realtime_tools::TestAsyncFunctionHandler async_class;
  async_class.initialize();
  async_class.get_handler().start_thread();
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  EXPECT_EQ(async_class.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  auto trigger_status = async_class.trigger();
  ASSERT_TRUE(trigger_status.first);
  ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  ASSERT_TRUE(async_class.get_handler().get_thread().joinable());
  ASSERT_TRUE(async_class.get_handler().is_trigger_cycle_in_progress());
  async_class.get_handler().wait_for_trigger_cycle_to_finish();
  async_class.get_handler().get_last_execution_time();
  ASSERT_FALSE(async_class.get_handler().is_trigger_cycle_in_progress());
  ASSERT_EQ(async_class.get_counter(), 1);

  // Trigger one more cycle
  async_class.reset_counter(std::numeric_limits<int>::max());
  trigger_status = async_class.trigger();
  ASSERT_TRUE(trigger_status.first);
  ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  async_class.get_handler().wait_for_trigger_cycle_to_finish();
  ASSERT_LE(async_class.get_counter(), std::numeric_limits<int>::max());

  std::this_thread::sleep_for(std::chrono::microseconds(10));
  // Trigger one more cycle to see exception handling
  ASSERT_THROW(async_class.trigger(), std::overflow_error);

  // now the async update should be preempted as there was an exception
  std::this_thread::sleep_for(std::chrono::microseconds(10));
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  async_class.get_handler().wait_for_trigger_cycle_to_finish();

  // Should rethrow the exception unless the reset_variables is called
  for (int i = 0; i < 50; i++) {
    ASSERT_TRUE(async_class.get_handler().is_running());
    ASSERT_THROW(async_class.trigger(), std::overflow_error);
  }
  async_class.get_handler().reset_variables();

  async_class.reset_counter(0);
  async_class.get_handler().start_thread();
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  trigger_status = async_class.trigger();
  ASSERT_TRUE(trigger_status.first);
  ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_TRUE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  ASSERT_TRUE(async_class.get_handler().get_thread().joinable());
  ASSERT_TRUE(async_class.get_handler().is_trigger_cycle_in_progress());
  ASSERT_TRUE(async_class.get_handler().pause_execution());
  async_class.get_handler().get_last_execution_time();
  ASSERT_FALSE(async_class.get_handler().is_trigger_cycle_in_progress());
  ASSERT_EQ(async_class.get_counter(), 1);
  async_class.get_handler().stop_thread();
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_TRUE(async_class.get_handler().is_stopped());
  async_class.get_handler().wait_for_trigger_cycle_to_finish();
}

TEST_F(AsyncFunctionHandlerTest, trigger_for_several_cycles_in_detached_scheduling_policy)
{
  realtime_tools::TestAsyncFunctionHandler async_class;

  rclcpp::NodeOptions node_options;
  node_options.arguments(
    {"--ros-args", "-p", "scheduling_policy:=detached", "-p", "wait_until_initial_trigger:=false",
     "-p", "execution_rate:=500", "-p", "thread_priority:=60", "-p", "cpu_affinity:=[0]"});
  node_options.allow_undeclared_parameters(true);
  node_options.automatically_declare_parameters_from_overrides(true);
  rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("test_node", node_options);
  realtime_tools::AsyncFunctionHandlerParams params;
  params.clock = node->get_clock();
  params.initialize(node, "");
  async_class.initialize(params);
  ASSERT_EQ(
    async_class.get_handler().get_params().scheduling_policy,
    realtime_tools::AsyncSchedulingPolicy::DETACHED);
  ASSERT_FALSE(async_class.get_handler().get_params().wait_until_initial_trigger);
  ASSERT_EQ(async_class.get_handler().get_params().exec_rate, 500);
  ASSERT_EQ(async_class.get_handler().get_params().thread_priority, 60);
  ASSERT_EQ(async_class.get_handler().get_params().cpu_affinity_cores.size(), 1u);
  ASSERT_EQ(async_class.get_handler().get_params().cpu_affinity_cores[0], 0);
  ASSERT_TRUE(async_class.get_handler().is_initialized());
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_FALSE(async_class.get_handler().is_stopped());
  async_class.get_handler().start_thread();

  // The worker pins itself to core 0 before its loop starts, which took >40 ms on a busy CI runner,
  // so measure the rate from the first execution instead of from start_thread()
  const auto wait_start = std::chrono::steady_clock::now();
  while (async_class.get_counter() == 0) {
    ASSERT_LT(std::chrono::steady_clock::now() - wait_start, std::chrono::seconds(5))
      << "The DETACHED loop should start without a trigger";
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  const auto loop_start = std::chrono::steady_clock::now();
  const int counter_at_loop_start = async_class.get_counter();

  EXPECT_EQ(async_class.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  const auto expect_detached_rate = [&](
                                      int executions, std::chrono::steady_clock::time_point since) {
    const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - since;
    const double max_executions = elapsed.count() * params.exec_rate + 2;
    EXPECT_LE(executions, max_executions) << "The DETACHED loop ran faster than its exec_rate";
    EXPECT_GE(executions, 0.5 * max_executions) << "The DETACHED loop stalled";
  };

  const int total_cycles = 3;
  for (int i = 1; i <= total_cycles; i++) {
    std::this_thread::sleep_until(loop_start + std::chrono::seconds(i));
    const auto trigger_status = async_class.trigger();
    ASSERT_TRUE(trigger_status.first)
      << "Trigger should be successful in DETACHED scheduling policy";
    ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
    expect_detached_rate(async_class.get_counter() - counter_at_loop_start, loop_start);
  }

  // Now, let's pause the thread and then check if it is updating or not
  ASSERT_TRUE(async_class.get_handler().pause_execution());
  RCLCPP_INFO(
    rclcpp::get_logger("test_async_function_handler"), "Async function handler paused, counter: %d",
    async_class.get_counter());
  const auto counter_post_pause = async_class.get_counter();
  std::this_thread::sleep_for(std::chrono::seconds(2));
  ASSERT_EQ(counter_post_pause, async_class.get_counter());

  // Now, resume the callback and see if it is working
  RCLCPP_INFO(
    rclcpp::get_logger("test_async_function_handler"),
    "Resuming async function handler, counter: %d", async_class.get_counter());
  const auto resume_time = std::chrono::steady_clock::now();
  auto trigger_status = async_class.trigger();
  ASSERT_TRUE(trigger_status.first);
  ASSERT_EQ(realtime_tools::return_type::OK, trigger_status.second);
  std::this_thread::sleep_for(std::chrono::seconds(2));
  expect_detached_rate(async_class.get_counter() - counter_post_pause, resume_time);

  async_class.get_handler().stop_thread();

  // now the async update should be preempted
  ASSERT_FALSE(async_class.get_handler().is_running());
  ASSERT_TRUE(async_class.get_handler().is_stopped());
}

TEST_F(AsyncFunctionHandlerTest, self_paced_scheduling_policy_respects_minimum_period)
{
  realtime_tools::TestAsyncFunctionHandler async_class;

  rclcpp::NodeOptions node_options;
  node_options.arguments(
    {"--ros-args", "-p", "scheduling_policy:=self_paced", "-p", "wait_until_initial_trigger:=false",
     "-p", "execution_rate:=200"});
  node_options.allow_undeclared_parameters(true);
  node_options.automatically_declare_parameters_from_overrides(true);
  rclcpp::Node::SharedPtr node =
    std::make_shared<rclcpp::Node>("test_node_self_paced", node_options);
  realtime_tools::AsyncFunctionHandlerParams params;
  params.clock = node->get_clock();
  params.initialize(node, "");
  async_class.initialize(params);
  ASSERT_EQ(
    async_class.get_handler().get_params().scheduling_policy,
    realtime_tools::AsyncSchedulingPolicy::SELF_PACED);

  async_class.get_handler().start_thread();
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  EXPECT_EQ(async_class.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // The mock callback sleeps for 10 us. This is less than 10% of the 5 ms period, so the
  // handler sleeps for 100 us. The test expects at most 10000 cycles in one second.
  std::this_thread::sleep_for(std::chrono::seconds(1));
  async_class.get_handler().stop_thread();
  const int counter_after_1s = async_class.get_counter();

  // A loop without sleep gives more than 50000 cycles.
  EXPECT_GT(counter_after_1s, 0);
  EXPECT_LE(counter_after_1s, 10000) << "The SELF_PACED policy must sleep for at least 100 us "
                                        "when the callback does not block.";
}

TEST_F(AsyncFunctionHandlerTest, self_paced_loop_does_not_block_other_threads)
{
  // The callback blocks for most of the period, like a callback that waits for the hardware.
  // Other threads must get the mutex of the handler in short time.
  realtime_tools::AsyncFunctionHandler<int> handler;
  std::atomic_int counter{0};
  realtime_tools::AsyncFunctionHandlerParams params;
  params.scheduling_policy = realtime_tools::AsyncSchedulingPolicy::SELF_PACED;
  params.exec_rate = 500;
  params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  params.wait_until_initial_trigger = false;
  handler.init(
    [&counter](const rclcpp::Time &, const rclcpp::Duration &) {
      std::this_thread::sleep_for(std::chrono::microseconds(1800));
      counter++;
      return 0;
    },
    params);
  handler.start_thread();
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  ASSERT_GT(counter.load(), 0);

  const auto max_duration = std::chrono::milliseconds(20);
  for (int i = 0; i < 20; i++) {
    const auto start = std::chrono::steady_clock::now();
    handler.reset_variables();
    EXPECT_LT(std::chrono::steady_clock::now() - start, max_duration) << "reset_variables()";
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  // pause_execution() returns after the running callback finished
  auto start = std::chrono::steady_clock::now();
  ASSERT_TRUE(handler.pause_execution());
  EXPECT_LT(std::chrono::steady_clock::now() - start, max_duration) << "pause_execution()";
  const int counter_post_pause = counter.load();
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(counter_post_pause, counter.load());

  // resume
  const auto now = params.clock->now();
  ASSERT_TRUE(handler.trigger_async_callback(now, rclcpp::Duration(0, 2'000'000)).first);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_GT(counter.load(), counter_post_pause);

  start = std::chrono::steady_clock::now();
  handler.stop_thread();
  EXPECT_LT(std::chrono::steady_clock::now() - start, max_duration) << "stop_thread()";
  EXPECT_FALSE(handler.is_running());
}
