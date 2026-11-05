cmake_minimum_required(VERSION 3.8)

project(hanoi_mtc)


if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(
    -Wall
    -Wextra
    -Wpedantic
  )
endif()


find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)

find_package(
  moveit_task_constructor_core
  REQUIRED
)

find_package(
  moveit_ros_planning_interface
  REQUIRED
)

find_package(moveit_msgs REQUIRED)

find_package(geometry_msgs REQUIRED)

find_package(shape_msgs REQUIRED)

find_package(tf2_geometry_msgs REQUIRED)

find_package(tf2_ros REQUIRED)


# =========================================================
# MTC HOME TEST
# =========================================================

add_executable(
  mtc_home_test
  src/mtc_home_test.cpp
)

ament_target_dependencies(
  mtc_home_test
  rclcpp
  moveit_task_constructor_core
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  shape_msgs
  tf2_geometry_msgs
)


# =========================================================
# MTC PREGRASP TEST
# =========================================================

add_executable(
  mtc_pregrasp_test
  src/mtc_pregrasp_test.cpp
)

ament_target_dependencies(
  mtc_pregrasp_test
  rclcpp
  moveit_task_constructor_core
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  shape_msgs
  tf2_geometry_msgs
)


# =========================================================
# MTC PREGRASP IK / FRAME TEST
# =========================================================

add_executable(
  mtc_pregrasp_ik_test
  src/mtc_pregrasp_ik_test.cpp
)

ament_target_dependencies(
  mtc_pregrasp_ik_test
  rclcpp
  moveit_task_constructor_core
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  shape_msgs
  tf2_geometry_msgs
)


# =========================================================
# FRAME-BASED PICK AND PLACE
# =========================================================

add_executable(
  pick_place_small_ring
  src/pick_place_small_ring.cpp
)

ament_target_dependencies(
  pick_place_small_ring
  rclcpp
  moveit_task_constructor_core
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  shape_msgs
  tf2_geometry_msgs
)


# =========================================================
# IK ORIENTATION SCAN
# =========================================================

add_executable(
  ik_orientation_scan
  src/ik_orientation_scan.cpp
)

ament_target_dependencies(
  ik_orientation_scan
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
)


# =========================================================
# HANOI TF FRAMES
# =========================================================

add_executable(
  hanoi_scene_frames
  src/hanoi_scene_frames.cpp
)

ament_target_dependencies(
  hanoi_scene_frames
  rclcpp
  geometry_msgs
  tf2_ros
)


# =========================================================
# HANOI MOVEIT PLANNING SCENE
# =========================================================

add_executable(
  hanoi_planning_scene
  src/hanoi_planning_scene.cpp
)

ament_target_dependencies(
  hanoi_planning_scene
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  shape_msgs
)


# =========================================================
# PREGRASP COLLISION DIAGNOSTIC
# =========================================================

add_executable(
  pregrasp_collision_check
  src/pregrasp_collision_check.cpp
)

ament_target_dependencies(
  pregrasp_collision_check
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
)


# =========================================================
# PREGRASP OFFSET SCAN
# =========================================================

add_executable(
  pregrasp_offset_scan
  src/pregrasp_offset_scan.cpp
)

ament_target_dependencies(
  pregrasp_offset_scan
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
)


# =========================================================
# PREGRASP ORIENTATION COLLISION SCAN
# =========================================================

add_executable(
  pregrasp_orientation_collision_scan
  src/pregrasp_orientation_collision_scan.cpp
)

ament_target_dependencies(
  pregrasp_orientation_collision_scan
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
)

# =========================================================
# COLLISION-AWARE IK TEST
# =========================================================

add_executable(
  collision_aware_ik_test
  src/collision_aware_ik_test.cpp
)

ament_target_dependencies(
  collision_aware_ik_test
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
)

# =========================================================
# HANOI FULL POSE TARGETS
# =========================================================

add_executable(
  hanoi_pose_targets
  src/hanoi_pose_targets.cpp
)

ament_target_dependencies(
  hanoi_pose_targets
  rclcpp
  geometry_msgs
)

# =========================================================
# HANOI POSE PLAN TEST
# =========================================================

add_executable(
  hanoi_pose_plan_test
  src/hanoi_pose_plan_test.cpp
)

ament_target_dependencies(
  hanoi_pose_plan_test
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
)

add_executable(pregrasp_cartesian_descend_test
  src/pregrasp_cartesian_descend_test.cpp
)

ament_target_dependencies(pregrasp_cartesian_descend_test
  rclcpp
  geometry_msgs
  moveit_ros_planning_interface
  moveit_core
  moveit_msgs
)
# =========================================================
# INSTALL EXECUTABLES
# =========================================================

install(
  TARGETS
    mtc_home_test
    mtc_pregrasp_test
    mtc_pregrasp_ik_test
    pick_place_small_ring
    ik_orientation_scan
    hanoi_scene_frames
    hanoi_planning_scene
    pregrasp_collision_check
    pregrasp_offset_scan
    pregrasp_orientation_collision_scan
    collision_aware_ik_test
    hanoi_pose_targets
    hanoi_pose_plan_test
    pregrasp_cartesian_descend_test
  DESTINATION
    lib/${PROJECT_NAME}
)


# =========================================================
# INSTALL PYTHON SCRIPTS
# =========================================================

install(
  PROGRAMS
    scripts/mtc_pregrasp_python_test.py

  DESTINATION
    lib/${PROJECT_NAME}
)


# =========================================================
# INSTALL LAUNCH FILES
# =========================================================

install(
  DIRECTORY
    launch

  DESTINATION
    share/${PROJECT_NAME}
)


# =========================================================
# TESTING
# =========================================================

if(BUILD_TESTING)

  find_package(
    ament_lint_auto
    REQUIRED
  )

  set(
    ament_cmake_copyright_FOUND
    TRUE
  )

  set(
    ament_cmake_cpplint_FOUND
    TRUE
  )

  ament_lint_auto_find_test_dependencies()

endif()


ament_package()
