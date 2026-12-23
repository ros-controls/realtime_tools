***************************************
Exchange data between different threads
***************************************
This package contains different concepts for exchanging data between different threads. In the following, a guideline for the usage for ros2_controllers is given.

Provided concepts
=================

RealtimeThreadSafeBox
---------------------
A Box that ensures thread-safe access to the boxed contents. Access is best effort. If it can not lock it will return.

RealtimeTripleBuffer
---------------------
A lock-free single-producer single-consumer channel that always holds the latest value. Three slots are preallocated and the writer and reader only swap slot indices with one atomic exchange, so neither side ever blocks, fails or allocates. It is wait-free on targets where that exchange is a single instruction (e.g. x86-64, ARMv8.1+ with LSE atomics). Intermediate values are dropped.

.. code-block:: cpp

   #include <realtime_tools/realtime_triple_buffer.hpp>

   // Preallocate every slot, e.g. with one entry per joint
   realtime_tools::RealtimeTripleBuffer<std::vector<double>> positions{std::vector<double>(n_joints)};

   // Driver thread (single writer): fill the slot in place, then publish it
   auto & slot = positions.write_buffer();
   std::copy(raw.begin(), raw.end(), slot.begin());
   positions.publish();

   // Realtime thread (single reader): always get the latest published value
   if (positions.has_new_data()) { /* optional: react to fresh data */ }
   const auto & latest = positions.read();

LockFreeQueue
---------------------
This class provides a base implementation for lock-free queues on top of `Boost.Lockfree <https://www.boost.org/doc/libs/latest/doc/html/lockfree.html>`__ for lock-free queues with various functionalities, such as pushing, popping, and checking the state of the queue. It supports both single-producer single-consumer (SPSC) and multiple-producer multiple-consumer (MPMC) queues.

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

Guidelines
=================
There exist the following typical use-cases for ros2_controllers:

* Passing command messages from topic subscribers in a non-realtime thread to the realtime-thread (one-way).

   * If you care only about the latest received message, use the ``realtime_tools::RealtimeThreadSafeBox``, or the ``realtime_tools::RealtimeTripleBuffer`` if the realtime thread must never miss an update because of lock contention.
   * If you care about the intermediate messages, i.e., receiving more than one message before the realtime-thread can process it: Use the ``realtime_tools::LockFreeQueue`` and set a suitable queue size for your application, i.e., consider the maximum expected topic rate vs controller update rate.

* Passing the latest sample from a hardware driver thread to the realtime thread (one-way, e.g. in ``read()``): Use the ``realtime_tools::RealtimeTripleBuffer``. Neither the driver nor the control loop ever blocks.

* Send data from the realtime thread to the non-realtime thread for publishing data (one-way): Use the ``realtime_tools::RealtimePublisher``. Use its wait-free mode (``QueueCapacity > 0``) if the realtime thread must never take a lock or make a syscall.

* Exchange data (two-way) between a non-realtime thread and a realtime-thread like state information, current goals etc.:

   * For primitive types like ``bool``, you can simply use ``std::atomic<bool>``, see `cppreference <https://en.cppreference.com/w/cpp/atomic/atomic>`__.
   * For all other types, when missing some data samples from RT loop is not of major importance, then use the ``realtime_tools::RealtimeThreadSafeBox`` with ``try_set`` method. In the contrary situation, it is recommended to use ``realtime_tools::LockFreeQueue`` to avoid missing any samples.

***************************************
Other classes and helper methods
***************************************

Async Scheduling Policies
=========================
``realtime_tools`` allows hardware interfaces to be run in a thread separate from the main ``controller_manager`` thread.

The ``AsyncFunctionHandler`` supports three distinct scheduling policies as to how the asynchronous worker thread executes its callback.

.. _scheduling-policies:

SYNCHRONIZED
------------
In ``SYNCHRONIZED`` mode, the async worker thread does not govern its own timing. Instead, it waits on a condition variable and is explicitly triggered by the main thread.

Used when the asynchronous task must run in lockstep with the main control loop, but needs to be offloaded to a separate thread to prevent blocking the real-time path. Used with slow hardware interfaces doing heavy processing.

* **Scheduling Control:** ``controller_manager`` main thread.
* **Sleep Mechanism:** Waits on a ``condition_variable`` from the main thread.

DETACHED
--------
In ``DETACHED`` mode, the async worker thread runs completely independently of the main ``controller_manager`` thread clock. It acts similarly to a standalone ROS 2 node, maintaining its own execution cycle based on a target ``exec_rate``.

Hardware interfaces that need to poll or update at a fixed, independent frequency.

* **Scheduling Control:** Internal software clock.
* **Sleep Mechanism:** Calculates the elapsed time and explicitly calls ``std::this_thread::sleep_until()``, same as ``ros2_control_node`` executable.

SELF_PACED
----------
In ``SELF_PACED`` mode, the async worker thread runs independently of the main thread and normally relies on the callback (for example, a blocking ``read()``) to pace execution. If the callback returns in less than 10% of the ``exec_rate`` period, the handler sleeps for 100 us to prevent CPU burning, with a warning.

Used when hardware interfaces must synchronize directly with an external hardware clock. Avoids drift between control loops of manipulator controllers and ``controller_manager`` thread. This requires the hardware interface to wait on a heartbeat/sync signal from hardware that a new control cycle can start.

Note that while the hardware interface is synchronized to the external hardware, controllers might still experience drift, as their ``update()`` is still called in the main ``controller_manager`` thread.

* **Scheduling Control:** Blocking in hardware interface ``read()`` function.
* **Sleep Mechanism:** None. Relies on a blocking hardware ``read()`` to pace the thread. The handler sleeps for 100 us only if the callback returns in less than 10% of the ``exec_rate`` period to prevent CPU burning.
