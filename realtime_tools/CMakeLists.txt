cmake_minimum_required(VERSION 3.16)
project(realtime_tools LANGUAGES CXX)

find_package(ros2_control_cmake REQUIRED)
set_compiler_options()

if(WIN32)
  add_compile_definitions(
    # For math constants
    _USE_MATH_DEFINES
    # Minimize Windows namespace collision
    NOMINMAX
    WIN32_LEAN_AND_MEAN
  )
  # set the same behavior for windows as it is on linux
  export_windows_symbols()
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  rclcpp
  rclcpp_action
  Threads
  rcpputils
  fmt
)

find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)
  find_package(Boost REQUIRED CONFIG)
else()
  find_package(Boost REQUIRED)
endif()

add_library(realtime_tools SHARED
  src/realtime_helpers.cpp
)
target_include_directories(realtime_tools PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/realtime_tools>
)
target_link_libraries(realtime_tools PUBLIC
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rcpputils::rcpputils
  Threads::Threads
  Boost::boost
  fmt::fmt)
if(UNIX AND NOT APPLE)
  target_link_libraries(realtime_tools PUBLIC cap)
endif()

# A library to detect a realtime kernel and set thread priority, if one is found
add_library(thread_priority SHARED
  src/realtime_helpers.cpp
)
target_include_directories(thread_priority PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/realtime_tools>
)
target_link_libraries(thread_priority PUBLIC rclcpp::rclcpp rclcpp_action::rclcpp_action rcpputils::rcpputils Threads::Threads)
if(UNIX AND NOT APPLE)
  target_link_libraries(thread_priority PUBLIC cap)
endif()

# Unit Tests
if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(lifecycle_msgs REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)
  find_package(test_msgs REQUIRED)
  find_package(fmt REQUIRED)
  find_package(benchmark REQUIRED)

  ament_add_gmock(thread_priority_tests test/thread_priority_tests.cpp)
  target_link_libraries(thread_priority_tests thread_priority)

  ament_add_gmock(realtime_thread_safe_box_tests test/realtime_thread_safe_box_tests.cpp)
  target_link_libraries(realtime_thread_safe_box_tests realtime_tools)

  ament_add_gmock(realtime_buffer_tests test/realtime_buffer_tests.cpp)
  target_link_libraries(realtime_buffer_tests realtime_tools)
  target_compile_definitions(realtime_buffer_tests PRIVATE SILENCE_DEPRECATION_WARNINGS)
  target_compile_options(
    realtime_buffer_tests
    PRIVATE
      "$<$<CXX_COMPILER_ID:MSVC>:/wd4996>"
      "$<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wno-deprecated-declarations>"
  )

  ament_add_gmock(realtime_triple_buffer_tests test/realtime_triple_buffer_tests.cpp)
  target_link_libraries(realtime_triple_buffer_tests realtime_tools)

  ament_add_gmock(lock_free_queue_tests test/lock_free_queue_tests.cpp)

  target_link_libraries(lock_free_queue_tests realtime_tools Boost::boost)
  if(UNIX AND NOT APPLE)
    target_link_libraries(lock_free_queue_tests atomic)
  endif()

  ament_add_gmock(realtime_publisher_tests
                  test/realtime_publisher.test
                  test/realtime_publisher_tests.cpp)
  target_link_libraries(realtime_publisher_tests realtime_tools ${test_msgs_TARGETS})

  ament_add_gmock(realtime_publisher_queue_mode_tests
                  test/realtime_publisher_queue_mode.test
                  test/realtime_publisher_queue_mode_tests.cpp)
  target_link_libraries(realtime_publisher_queue_mode_tests realtime_tools ${test_msgs_TARGETS})

  ament_add_gmock(realtime_server_goal_handle_tests
                  test/realtime_server_goal_handle.test
                  test/realtime_server_goal_handle_tests.cpp)
  target_link_libraries(realtime_server_goal_handle_tests realtime_tools ${test_msgs_TARGETS})

  ament_add_gmock(test_async_function_handler test/test_async_function_handler.cpp)
  target_link_libraries(test_async_function_handler
                        realtime_tools
                        thread_priority
                        ${lifecycle_msgs_TARGETS}
                        rclcpp_lifecycle::rclcpp_lifecycle
                        fmt::fmt)

  if(NOT WIN32)
    ament_add_gmock(realtime_mutex_tests test/realtime_mutex_tests.cpp)
    target_link_libraries(realtime_mutex_tests realtime_tools)

    # Uses POSIX thread scheduling APIs, and benchmark::AddCustomContext/Shutdown from 1.5.5.
    if(benchmark_VERSION VERSION_GREATER_EQUAL 1.5.5)
      add_executable(realtime_publishers_benchmark benchmark/realtime_publishers_benchmark.cpp)
      target_link_libraries(realtime_publishers_benchmark
                            benchmark::benchmark
                            realtime_tools
                            ${test_msgs_TARGETS})
    else()
      message(STATUS "Skipping realtime_publishers_benchmark: needs Google Benchmark >= 1.5.5, found '${benchmark_VERSION}'")
    endif()
  endif()
endif()

# Install
install(
  DIRECTORY include/
  DESTINATION include/realtime_tools
)
install(TARGETS realtime_tools thread_priority
  EXPORT export_realtime_tools
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(export_realtime_tools HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package(CONFIG_EXTRAS cmake/realtime_tools-extras.cmake)
