RealtimePublisher
---------------------
The ``realtime_tools::RealtimePublisher`` allows users that write C++ ros2_controllers to publish messages on a ROS topic from a hard realtime loop. The normal ROS publisher is not realtime safe, and should not be used from within the update loop of a realtime controller. The realtime publisher is a wrapper around the ROS publisher; the wrapper creates an extra non-realtime thread that publishes messages on a ROS topic. The example below shows a typical usage of the realtime publisher in the ``on_configure()`` (non-realtime method) and ``update()`` (realtime method) methods of a realtime controller:

.. code-block:: cpp

  #include <realtime_tools/realtime_publisher.hpp>

  class MyController : public controller_interface::ControllerInterface
  {
  ...
  private:
    std::unique_ptr<realtime_tools::RealtimePublisher<my_msgs::msg::MyMsg>> state_publisher_;
    std::shared_ptr<rclcpp::Publisher<my_msgs::msg::MyMsg>> s_publisher_;
    my_msgs::msg::MyMsg some_msg_;
  }

  controller_interface::CallbackReturn MyController::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/)
  {
    ...
    s_publisher_ = get_node()->create_publisher<my_msgs::msg::MyMsg>(
      "~/status", rclcpp::SystemDefaultsQoS());
    state_publisher_ =
      std::make_unique<realtime_tools::RealtimePublisher<my_msgs::msg::MyMsg>>(s_publisher_);
    some_msg_.header.frame_id = params_.frame_id;
    ...
  }

  controller_interface::return_type MyController::update(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
  {
    ...
    // Publish controller state
    some_msg_.header.stamp = get_node()->now();
    // Fill in the rest of the message
    ....
    state_publisher_->try_publish(some_msg_);
  }

Wait-free mode
~~~~~~~~~~~~~~~~~~~~
``try_publish()`` takes a mutex (``try_lock``) and wakes the publishing thread through a condition variable, which usually costs a syscall on the realtime thread. Setting the second template argument ``QueueCapacity`` to a value greater than 0 switches to a wait-free mode instead: ``try_publish()`` copies the message into a preallocated slot of a lock-free single-producer single-consumer queue, without locks or syscalls. If no slot is free, the message is dropped and ``try_publish()`` returns ``false``.

The guarantee holds only while copying the message does not allocate, because the allocator may take a lock. Slots are reused and keep their capacity, so a message with only fixed-size fields never allocates, and one with strings or sequences stops allocating once each of the ``QueueCapacity + 1`` slots has held a message at least as large. Messages that grow past that size allocate again, and sequences of strings or nested messages that shrink and grow free and reallocate their elements.

.. code-block:: cpp

  // Up to 2 messages can wait while another one is being published.
  std::unique_ptr<realtime_tools::RealtimePublisher<my_msgs::msg::MyMsg, 2>> state_publisher_;

  // Optionally pass the poll sleep of the publishing thread as the last constructor argument.
  state_publisher_ =
    std::make_unique<realtime_tools::RealtimePublisher<my_msgs::msg::MyMsg, 2>>(
      get_node(), "~/state", rclcpp::SystemDefaultsQoS(), rclcpp::PublisherOptions(),
      std::chrono::microseconds(100));

Differences from the default mode:

* The publishing thread polls the queue, sleeping for a duration set at construction (default 50 us) that trades delivery latency for CPU usage. Sleeps much shorter than the default can use a large share of a core when the thread runs with ``SCHED_FIFO``, because Linux does not extend realtime threads' sleeps the way it does for normal threads. Destruction can block for up to one sleep.
* Up to ``QueueCapacity`` messages can wait while another one is being published.
* ``stop()`` (also called by the destructor) discards messages that have not been published yet.
* ``try_publish()`` and ``can_publish()`` must only be called from one thread.
* ``get_mutex()`` is not available, since the realtime path has no mutex.

In both modes, the publishing thread starts on construction, and ``get_thread()`` gives access to it, e.g. to pin it with ``realtime_tools::set_thread_affinity``.

Run the benchmark in ``realtime_tools/benchmark/realtime_publishers_benchmark.cpp`` to see which mode makes sense on your system. It compares push time, delivery latency, CPU usage and drop rate of both modes. It is built with the tests and needs Google Benchmark 1.5.5 or newer. Build in release mode and pin the threads to separate, ideally isolated, cores:

.. code-block:: bash

  colcon build --packages-select realtime_tools --cmake-args -DCMAKE_BUILD_TYPE=Release
  ./build/realtime_tools/realtime_publishers_benchmark \
    --producer_cpu=2 --publisher_cpu=3 --rt_priority=80

The thread placement flags are optional, and ``--rt_priority`` needs realtime privileges. See the comment at the top of the file for all flags and for what each column means.
