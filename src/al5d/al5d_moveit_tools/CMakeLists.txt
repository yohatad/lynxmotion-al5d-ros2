cmake_minimum_required(VERSION 3.8)
project(al5d_moveit_tools)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
find_package(ament_cmake REQUIRED)
find_package(moveit_core REQUIRED)
# moveit_setup_srdf_plugins' exported target links these but its config does not find them
find_package(pluginlib REQUIRED)
find_package(moveit_setup_framework REQUIRED)
find_package(moveit_setup_srdf_plugins REQUIRED)
find_package(urdf REQUIRED)
find_package(srdfdom REQUIRED)

add_executable(collision_tool src/collision_tool.cpp)
target_link_libraries(collision_tool
  moveit_core::moveit_robot_model moveit_core::moveit_robot_state moveit_core::moveit_planning_scene
  moveit_core::moveit_collision_detection moveit_setup_srdf_plugins::moveit_setup_srdf_plugins
  urdf::urdf srdfdom::srdfdom)
# Gazebo: drives the finger joints from "Gripper" (they are mimic joints only in the MoveIt model).
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
add_executable(gz_finger_relay src/gz_finger_relay.cpp)
target_link_libraries(gz_finger_relay rclcpp::rclcpp ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})

install(TARGETS collision_tool gz_finger_relay DESTINATION lib/${PROJECT_NAME})

# Planning request adapter: clamps tiny start-state bound excursions (Gazebo), before CheckStartStateBounds.
add_library(al5d_clamp_start_state_bounds SHARED src/clamp_start_state_bounds.cpp)
target_link_libraries(al5d_clamp_start_state_bounds
  moveit_core::moveit_planning_interface moveit_core::moveit_planning_scene moveit_core::moveit_robot_state
  pluginlib::pluginlib rclcpp::rclcpp)
install(TARGETS al5d_clamp_start_state_bounds
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
pluginlib_export_plugin_description_file(moveit_core request_adapters_plugin_description.xml)
ament_package()
