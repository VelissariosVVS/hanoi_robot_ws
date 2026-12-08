cmake_minimum_required(VERSION 3.22)
project(hanoi_task_planning)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)

add_executable(small_ring_transfer
  src/small_ring_transfer.cpp
)

target_compile_features(small_ring_transfer PRIVATE cxx_std_17)

ament_target_dependencies(small_ring_transfer
  rclcpp
  geometry_msgs
  moveit_msgs
  moveit_ros_planning_interface
  moveit_task_constructor_core
)

install(TARGETS small_ring_transfer
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/thor_rviz_playback.py DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()