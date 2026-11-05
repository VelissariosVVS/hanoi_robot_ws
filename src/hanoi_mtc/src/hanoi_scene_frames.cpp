#include <chrono>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>


using namespace std::chrono_literals;


geometry_msgs::msg::TransformStamped makeTransform(
  const rclcpp::Time& stamp,
  const std::string& parent,
  const std::string& child,
  double x,
  double y,
  double z)
{
  geometry_msgs::msg::TransformStamped tf;

  tf.header.stamp = stamp;
  tf.header.frame_id = parent;
  tf.child_frame_id = child;

  tf.transform.translation.x = x;
  tf.transform.translation.y = y;
  tf.transform.translation.z = z;

  tf.transform.rotation.x = 0.0;
  tf.transform.rotation.y = 0.0;
  tf.transform.rotation.z = 0.0;
  tf.transform.rotation.w = 1.0;

  return tf;
}


int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<rclcpp::Node>(
      "hanoi_scene_frames");


  auto broadcaster =
    std::make_shared<
      tf2_ros::StaticTransformBroadcaster>(
        node);


  const auto stamp =
    node->now();


  // =========================================================
  // HANOI ENVIRONMENT TF TREE
  // =========================================================
  //
  // world
  //   |
  //  base
  //   |
  //   +-- hanoi_board_frame
  //        |
  //        +-- peg_a_frame
  //        |     |
  //        |     +-- ring_small_frame
  //        |
  //        +-- peg_b_frame
  //        |
  //        +-- peg_c_frame
  //
  // ring_small_frame represents the INITIAL pose of ring_small.
  //
  // During the MTC task, ring_small will later be attached to
  // tool0 inside the MoveIt PlanningScene.
  //
  // This frame is needed so that the PREGRASP pose can be
  // expressed relative to the center of ring_small.
  // =========================================================


  // ---------------------------------------------------------
  // Board top center
  //
  // The board top center is:
  //
  // x = 0.20 m in front of base
  // y = 0.00 m
  // z = 0.10 m above base
  // ---------------------------------------------------------

  auto board_tf =
    makeTransform(
      stamp,
      "base",
      "hanoi_board_frame",
      0.25,
      0.0,
      0.10);


  // ---------------------------------------------------------
  // Peg A
  //
  // Located 0.11 m toward negative Y
  // relative to board center.
  // ---------------------------------------------------------

  auto peg_a_tf =
    makeTransform(
      stamp,
      "hanoi_board_frame",
      "peg_a_frame",
      0.0,
      -0.11,
      0.0);


  // ---------------------------------------------------------
  // Peg B
  //
  // Located at board center in Y.
  // ---------------------------------------------------------

  auto peg_b_tf =
    makeTransform(
      stamp,
      "hanoi_board_frame",
      "peg_b_frame",
      0.0,
      0.0,
      0.0);


  // ---------------------------------------------------------
  // Peg C
  //
  // Located 0.11 m toward positive Y
  // relative to board center.
  // ---------------------------------------------------------

  auto peg_c_tf =
    makeTransform(
      stamp,
      "hanoi_board_frame",
      "peg_c_frame",
      0.0,
      0.11,
      0.0);


  // ---------------------------------------------------------
  // Small ring initial frame
  //
  // ring_small is created in the PlanningScene with:
  //
  // frame     = peg_a_frame
  // center_z  = 0.025 m
  //
  // Therefore the center of ring_small is:
  //
  // peg_a_frame
  //     |
  //     +-- z = 0.025 m
  //           |
  //           +-- ring_small_frame
  // ---------------------------------------------------------

  auto ring_small_tf =
    makeTransform(
      stamp,
      "peg_a_frame",
      "ring_small_frame",
      0.0,
      0.0,
      0.050);


  // ---------------------------------------------------------
  // Publish all static transforms
  // ---------------------------------------------------------

  broadcaster->sendTransform(
    {
      board_tf,
      peg_a_tf,
      peg_b_tf,
      peg_c_tf,
      ring_small_tf
    });


  // ---------------------------------------------------------
  // Log published TF tree
  // ---------------------------------------------------------

  RCLCPP_INFO(
    node->get_logger(),
    "Published Hanoi scene frames:");

  RCLCPP_INFO(
    node->get_logger(),
    "  base -> hanoi_board_frame");

  RCLCPP_INFO(
    node->get_logger(),
    "  hanoi_board_frame -> peg_a_frame");

  RCLCPP_INFO(
    node->get_logger(),
    "  hanoi_board_frame -> peg_b_frame");

  RCLCPP_INFO(
    node->get_logger(),
    "  hanoi_board_frame -> peg_c_frame");

  RCLCPP_INFO(
    node->get_logger(),
    "  peg_a_frame -> ring_small_frame");

  RCLCPP_INFO(
    node->get_logger(),
    "ring_small_frame global initial position:");

  RCLCPP_INFO(
    node->get_logger(),
    "  x = 0.200 m");

  RCLCPP_INFO(
    node->get_logger(),
    "  y = -0.110 m");

  RCLCPP_INFO(
    node->get_logger(),
    "  z = 0.150 m");


  rclcpp::spin(node);

  rclcpp::shutdown();

  return 0;
}