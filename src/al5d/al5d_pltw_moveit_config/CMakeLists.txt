cmake_minimum_required(VERSION 3.22)
project(al5d_pltw_moveit_config)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/moveit_smoke_test.py scripts/add_table.py scripts/gz_leave_spawn_limits.py
  scripts/brick_pick_and_place.py DESTINATION lib/${PROJECT_NAME})
ament_package()
