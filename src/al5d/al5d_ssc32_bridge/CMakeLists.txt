cmake_minimum_required(VERSION 3.8)
project(al5d_ssc32_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(coro_common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# configuration file, pulse conversion and serial port: no ROS, unit-testable without hardware
add_library(ssc32_core STATIC
  src/robot_config.cpp
  src/servo_conversion.cpp
  src/serial_port.cpp
)
target_include_directories(ssc32_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(ssc32_core PUBLIC coro_common::coro_common)

add_executable(ssc32_bridge src/ssc32_bridge.cpp)
target_link_libraries(ssc32_bridge ssc32_core)
ament_target_dependencies(ssc32_bridge rclcpp std_msgs sensor_msgs)

install(TARGETS ssc32_bridge DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  # as in the other packages: no house-style checkers (copyright header, cpplint, uncrustify)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # partly with module 4's installed robot configuration files, which the bridge reads too
  ament_add_gtest(test_servo_conversion test/test_servo_conversion.cpp)
  target_link_libraries(test_servo_conversion ssc32_core)

  ament_add_gtest(test_robot_config test/test_robot_config.cpp)
  target_link_libraries(test_robot_config ssc32_core)

  ament_add_gtest(test_serial_port test/test_serial_port.cpp)
  target_link_libraries(test_serial_port ssc32_core util)

  ament_add_pytest_test(test_launch_file test/test_launch_file.py)

  # the bridge node against a fake SSC-32U on a pseudo-terminal
  add_launch_test(test/test_bridge_fake_board.py TIMEOUT 120 ENV ROS_DOMAIN_ID=54)
endif()

ament_package()
