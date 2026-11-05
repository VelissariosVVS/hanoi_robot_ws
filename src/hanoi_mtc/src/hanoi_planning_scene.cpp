#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>

#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_msgs/msg/collision_object.hpp>

#include <rclcpp/rclcpp.hpp>

#include <shape_msgs/msg/solid_primitive.hpp>


using namespace std::chrono_literals;


// =========================================================
// POSE HELPER
// =========================================================

geometry_msgs::msg::Pose makePose(
  double x,
  double y,
  double z,
  double yaw = 0.0)
{
  geometry_msgs::msg::Pose pose;

  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;

  pose.orientation.x = 0.0;
  pose.orientation.y = 0.0;
  pose.orientation.z = std::sin(yaw / 2.0);
  pose.orientation.w = std::cos(yaw / 2.0);

  return pose;
}


// =========================================================
// BOX
// =========================================================

moveit_msgs::msg::CollisionObject makeBox(
  const std::string& id,
  const std::string& frame,
  double size_x,
  double size_y,
  double size_z,
  double x,
  double y,
  double z)
{
  moveit_msgs::msg::CollisionObject object;

  object.id = id;
  object.header.frame_id = frame;

  shape_msgs::msg::SolidPrimitive primitive;

  primitive.type =
    shape_msgs::msg::SolidPrimitive::BOX;

  primitive.dimensions.resize(3);

  primitive.dimensions[
    shape_msgs::msg::SolidPrimitive::BOX_X] =
      size_x;

  primitive.dimensions[
    shape_msgs::msg::SolidPrimitive::BOX_Y] =
      size_y;

  primitive.dimensions[
    shape_msgs::msg::SolidPrimitive::BOX_Z] =
      size_z;

  object.primitives.push_back(
    primitive);

  object.primitive_poses.push_back(
    makePose(
      x,
      y,
      z));

  object.operation =
    moveit_msgs::msg::CollisionObject::ADD;

  return object;
}


// =========================================================
// CYLINDER
// =========================================================

moveit_msgs::msg::CollisionObject makeCylinder(
  const std::string& id,
  const std::string& frame,
  double radius,
  double height,
  double center_z)
{
  moveit_msgs::msg::CollisionObject object;

  object.id = id;
  object.header.frame_id = frame;

  shape_msgs::msg::SolidPrimitive primitive;

  primitive.type =
    shape_msgs::msg::SolidPrimitive::CYLINDER;

  primitive.dimensions.resize(2);

  primitive.dimensions[
    shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT] =
      height;

  primitive.dimensions[
    shape_msgs::msg::SolidPrimitive::CYLINDER_RADIUS] =
      radius;

  object.primitives.push_back(
    primitive);

  object.primitive_poses.push_back(
    makePose(
      0.0,
      0.0,
      center_z));

  object.operation =
    moveit_msgs::msg::CollisionObject::ADD;

  return object;
}


// =========================================================
// RING
//
// Ring approximation using 24 box segments.
// =========================================================

moveit_msgs::msg::CollisionObject makeRing(
  const std::string& id,
  const std::string& frame,
  double inner_radius,
  double outer_radius,
  double height,
  double center_z)
{
  moveit_msgs::msg::CollisionObject object;

  object.id = id;
  object.header.frame_id = frame;

  constexpr int segments = 24;

  constexpr double pi =
    3.14159265358979323846;

  const double radial_width =
    outer_radius - inner_radius;

  const double middle_radius =
    (outer_radius + inner_radius) / 2.0;

  const double tangential_length =
    2.0 *
    middle_radius *
    std::sin(pi / segments) *
    1.08;

  for (int i = 0; i < segments; ++i)
  {
    const double angle =
      2.0 *
      pi *
      static_cast<double>(i) /
      static_cast<double>(segments);

    shape_msgs::msg::SolidPrimitive primitive;

    primitive.type =
      shape_msgs::msg::SolidPrimitive::BOX;

    primitive.dimensions.resize(3);

    primitive.dimensions[
      shape_msgs::msg::SolidPrimitive::BOX_X] =
        radial_width;

    primitive.dimensions[
      shape_msgs::msg::SolidPrimitive::BOX_Y] =
        tangential_length;

    primitive.dimensions[
      shape_msgs::msg::SolidPrimitive::BOX_Z] =
        height;

    const double x =
      middle_radius *
      std::cos(angle);

    const double y =
      middle_radius *
      std::sin(angle);

    object.primitives.push_back(
      primitive);

    object.primitive_poses.push_back(
      makePose(
        x,
        y,
        center_z,
        angle));
  }

  object.operation =
    moveit_msgs::msg::CollisionObject::ADD;

  return object;
}


// =========================================================
// MAIN
// =========================================================

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<rclcpp::Node>(
      "hanoi_planning_scene");

  RCLCPP_INFO(
    node->get_logger(),
    "Creating Hanoi MoveIt PlanningScene...");

  rclcpp::executors::MultiThreadedExecutor executor;

  executor.add_node(node);

  std::thread spin_thread(
    [&executor]()
    {
      executor.spin();
    });

  std::this_thread::sleep_for(
    2s);

  moveit::planning_interface::PlanningSceneInterface
    planning_scene_interface;

  std::vector<
    moveit_msgs::msg::CollisionObject>
    collision_objects;


  // =========================================================
  // BOARD
  //
  // Real dimensions:
  // length = 0.30 m
  // width  = 0.20 m
  // height = 0.10 m
  //
  // hanoi_board_frame is at the TOP CENTER of the board.
  //
  // The 0.30 m dimension follows Y because the three pegs
  // are arranged along the Y axis.
  // =========================================================

  collision_objects.push_back(
    makeBox(
      "hanoi_table",
      "hanoi_board_frame",
      0.20,
      0.30,
      0.10,
      0.0,
      0.0,
      -0.05));


  // =========================================================
  // PEGS
  //
  // Real dimensions:
  // diameter = 0.013 m
  // radius   = 0.0065 m
  // height   = 0.08 m
  //
  // peg_*_frame is located on the board top surface.
  // Therefore peg center_z = 0.04 m.
  // =========================================================

  collision_objects.push_back(
    makeCylinder(
      "peg_A",
      "peg_a_frame",
      0.0065,
      0.08,
      0.04));

  collision_objects.push_back(
    makeCylinder(
      "peg_B",
      "peg_b_frame",
      0.0065,
      0.08,
      0.04));

  collision_objects.push_back(
    makeCylinder(
      "peg_C",
      "peg_c_frame",
      0.0065,
      0.08,
      0.04));


  // =========================================================
  // INITIAL HANOI STATE
  //
  // All rings start stacked on Peg A.
  //
  // Each ring thickness = 0.020 m
  //
  // Large:
  //   center_z = 0.010 m
  //
  // Medium:
  //   center_z = 0.030 m
  //
  // Small:
  //   center_z = 0.050 m
  // =========================================================


  // LARGE
  //
  // Outer diameter = 0.100 m
  // Inner diameter = 0.080 m
  collision_objects.push_back(
    makeRing(
      "ring_large",
      "peg_a_frame",
      0.040,
      0.050,
      0.020,
      0.010));


  // MEDIUM
  //
  // Outer diameter = 0.085 m
  // Inner diameter = 0.065 m
  collision_objects.push_back(
    makeRing(
      "ring_medium",
      "peg_a_frame",
      0.0325,
      0.0425,
      0.020,
      0.030));


  // SMALL
  //
  // Outer diameter = 0.070 m
  // Inner diameter = 0.050 m
  collision_objects.push_back(
    makeRing(
      "ring_small",
      "peg_a_frame",
      0.025,
      0.035,
      0.020,
      0.050));


  // =========================================================
  // APPLY
  // =========================================================

  const bool success =
    planning_scene_interface.applyCollisionObjects(
      collision_objects);

  if (!success)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Failed to apply Hanoi PlanningScene.");

    executor.cancel();

    if (spin_thread.joinable())
    {
      spin_thread.join();
    }

    rclcpp::shutdown();

    return 1;
  }

  RCLCPP_INFO(
    node->get_logger(),
    "Hanoi PlanningScene successfully created.");

  RCLCPP_INFO(
    node->get_logger(),
    "Board: 0.20 x 0.30 x 0.10 m");

  RCLCPP_INFO(
    node->get_logger(),
    "Pegs: diameter 0.013 m, height 0.08 m");

  RCLCPP_INFO(
    node->get_logger(),
    "Initial Hanoi state:");

  RCLCPP_INFO(
    node->get_logger(),
    "  Peg A: large + medium + small");

  RCLCPP_INFO(
    node->get_logger(),
    "  Peg B: empty");

  RCLCPP_INFO(
    node->get_logger(),
    "  Peg C: empty");


  // Objects remain stored in move_group's PlanningScene.

  executor.cancel();

  if (spin_thread.joinable())
  {
    spin_thread.join();
  }

  rclcpp::shutdown();

  return 0;
}