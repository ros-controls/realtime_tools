RealtimePublisher
---------------------
The ``realtime_tools::RealtimePublisher`` allows users that write C++ ros2_controllers to publish messages on a ROS topic from a hard realtime loop. The normal ROS publisher is not realtime safe, and should not be used from within the update loop of a realtime controller. The realtime publisher wraps a ROS publisher with a dedicated non-realtime publishing thread and a fixed-capacity ``LockFreePooledSPSCQueue`` (defaulting to capacity 1, configurable via ``queue_size``).

Messages can be enqueued either by copying via ``try_publish(msg)`` or by filling a preallocated slot in place via ``try_publish([](auto & slot) { ... })`` to avoid heap allocations on the realtime thread when paired with the ``initial_msg`` constructor. Any messages still queued when ``stop()`` or the destructor is called are not published.

The example below shows a typical usage of the realtime publisher in the ``on_configure()`` (non-realtime method) and ``update()`` (realtime method) methods of a realtime controller:

.. code-block:: cpp

  #include <realtime_tools/realtime_publisher.hpp>

  class MyController : public controller_interface::ControllerInterface
  {
  ...
  private:
    std::unique_ptr<realtime_tools::RealtimePublisher<my_msgs::msg::MyMsg>> state_publisher_;
  };

  controller_interface::CallbackReturn MyController::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/)
  {
    ...
    my_msgs::msg::MyMsg initial_msg;
    initial_msg.header.frame_id = params_.frame_id;
    state_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<my_msgs::msg::MyMsg>>(
      get_node(), "~/status", rclcpp::SystemDefaultsQoS(), /*queue_size=*/4, initial_msg);
    ...
  }

  controller_interface::return_type MyController::update(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
  {
    ...
    // Fill a preallocated slot in place without blocking
    state_publisher_->try_publish([&](my_msgs::msg::MyMsg & msg) {
      msg.header.stamp = get_node()->now();
      // Fill in the rest of the message
    });
  }
