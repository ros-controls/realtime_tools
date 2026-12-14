WaitFreeRealtimePublisher
-------------------------
The ``realtime_tools::WaitFreeRealtimePublisher`` also publishes from a realtime loop through a separate non-realtime thread, but is wait-free. ``push()`` copies the message into a preallocated slot of a lock-free single-producer single-consumer queue. If no slot is free, the message is dropped and ``push()`` returns ``false``. Slots are reused, so after each slot has held a message of the current size, pushing does not allocate.

Differences from ``RealtimePublisher``:

* The publishing thread is not started on construction. Call ``start()``, or ``start(priority, cpu_affinity)`` to run it with ``SCHED_FIFO`` and pinned to specific CPUs (Linux only).
* The publishing thread polls the queue. ``sleep_poll_duration`` (constructor argument) trades delivery latency for CPU usage.
* Up to ``Capacity`` messages (template argument, default 2) can wait while another is being published.
* ``stop()`` (also called by the destructor) discards messages that have not been published yet.
* ``push()`` must only be called from one thread.

.. code-block:: cpp

  #include <realtime_tools/wait_free_realtime_publisher.hpp>

  class MyController : public controller_interface::ControllerInterface
  {
  ...
  private:
    std::unique_ptr<realtime_tools::WaitFreeRealtimePublisher<my_msgs::msg::MyMsg>> state_publisher_;
    my_msgs::msg::MyMsg some_msg_;
  }

  controller_interface::CallbackReturn MyController::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/)
  {
    ...
    auto publisher = get_node()->create_publisher<my_msgs::msg::MyMsg>(
      "~/status", rclcpp::SystemDefaultsQoS());
    state_publisher_ =
      std::make_unique<realtime_tools::WaitFreeRealtimePublisher<my_msgs::msg::MyMsg>>(publisher);
    state_publisher_->start();
    ...
  }

  controller_interface::return_type MyController::update(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
  {
    ...
    some_msg_.header.stamp = get_node()->now();
    // Fill in the rest of the message
    ....
    state_publisher_->push(some_msg_);
  }

Run the benchmark in ``realtime_tools/benchmark/realtime_publishers_benchmark.cpp`` to see which publisher makes sense on your system. It compares push time, delivery latency, CPU usage and drop rate of both publishers. It is built with the tests and needs Google Benchmark 1.5.5 or newer. Build in release mode and pin the threads to separate, ideally isolated, cores:

.. code-block:: bash

  colcon build --packages-select realtime_tools --cmake-args -DCMAKE_BUILD_TYPE=Release
  ./build/realtime_tools/realtime_publishers_benchmark \
    --producer_cpu=2 --publisher_cpu=3 --rt_priority=80

The thread placement flags are optional, and ``--rt_priority`` needs realtime privileges. See the comment at the top of the file for all flags and for what each column means.
