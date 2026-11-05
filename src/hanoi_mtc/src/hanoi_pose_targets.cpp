#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>

#include <rclcpp/rclcpp.hpp>




struct PegPose
{
  double x;
  double y;
  double z;
};


struct DiskSpec
{
  std::string name;
  double radius;
  double height;
};


geometry_msgs::msg::Quaternion makeQuaternionRy90()
{
  geometry_msgs::msg::Quaternion q;

  q.x = 0.0;
  q.y = std::sqrt(0.5);
  q.z = 0.0;
  q.w = std::sqrt(0.5);

  return q;
}


geometry_msgs::msg::PoseStamped makePoseStamped(
  const rclcpp::Time& stamp,
  const std::string& frame,
  double x,
  double y,
  double z,
  const geometry_msgs::msg::Quaternion& q)
{
  geometry_msgs::msg::PoseStamped pose;

  pose.header.stamp = stamp;
  pose.header.frame_id = frame;

  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = z;

  pose.pose.orientation = q;

  return pose;
}


void printPose(
  const rclcpp::Logger& logger,
  const std::string& name,
  const geometry_msgs::msg::PoseStamped& pose)
{
  RCLCPP_INFO(
    logger,
    "%s",
    name.c_str());

  RCLCPP_INFO(
    logger,
    "  frame = %s",
    pose.header.frame_id.c_str());

  RCLCPP_INFO(
    logger,
    "  position = [%.4f, %.4f, %.4f]",
    pose.pose.position.x,
    pose.pose.position.y,
    pose.pose.position.z);

  RCLCPP_INFO(
    logger,
    "  orientation = [%.4f, %.4f, %.4f, %.4f]",
    pose.pose.orientation.x,
    pose.pose.orientation.y,
    pose.pose.orientation.z,
    pose.pose.orientation.w);
}


int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<rclcpp::Node>(
      "hanoi_pose_targets");


  // =========================================================
  // CONSTANTS
  // =========================================================

  const double board_top_z = 0.10;

  const double pregrasp_clearance = 0.095;
  const double lift_clearance = 0.095;
  const double retreat_clearance = 0.095;


  // =========================================================
  // PEG POSITIONS
  //
  // Hanoi setup has been moved closer:
  // board center x = 0.20
  // =========================================================

  const PegPose peg_a {
    0.20,
    -0.11,
    board_top_z
  };

  const PegPose peg_b {
    0.20,
    0.00,
    board_top_z
  };

  const PegPose peg_c {
    0.20,
    0.11,
    board_top_z
  };


  // =========================================================
  // DISK DEFINITIONS
  // =========================================================

  const DiskSpec small {
    "small",
    0.028,
    0.010
  };

  const DiskSpec medium {
    "medium",
    0.036,
    0.010
  };

  const DiskSpec large {
    "large",
    0.044,
    0.010
  };


  // =========================================================
  // EXAMPLE MOVE
  //
  // small: Peg A -> Peg B
  //
  // We assume small is currently on top of medium + large.
  //
  // large center:
  // z = board_top + 0.005
  //
  // medium center:
  // z = board_top + 0.015
  //
  // small center:
  // z = board_top + 0.025
  // =========================================================

  const double source_disk_center_z =
    board_top_z + 0.025;


  // Target Peg B is empty.
  // Small ring center after placing:
  //
  // board_top + half ring height
  //
  const double target_disk_center_z =
    board_top_z + small.height / 2.0;


  const auto q =
    makeQuaternionRy90();


  const auto stamp =
    node->now();


  // =========================================================
  // 1. PREGRASP
  // =========================================================

  auto pregrasp =
    makePoseStamped(
      stamp,
      "world",
      peg_a.x,
      peg_a.y,
      source_disk_center_z + pregrasp_clearance,
      q);


  // =========================================================
  // 2. GRASP
  //
  // For now we place tool0 at the ring center height.
  //
  // Later, when final suction TCP is calibrated, this z will
  // be corrected using the actual tool offset.
  // =========================================================

  auto grasp =
    makePoseStamped(
      stamp,
      "world",
      peg_a.x,
      peg_a.y,
      source_disk_center_z,
      q);


  // =========================================================
  // 3. LIFT
  // =========================================================

  auto lift =
    makePoseStamped(
      stamp,
      "world",
      peg_a.x,
      peg_a.y,
      source_disk_center_z + lift_clearance,
      q);


  // =========================================================
  // 4. PREPLACE
  // =========================================================

  auto preplace =
    makePoseStamped(
      stamp,
      "world",
      peg_b.x,
      peg_b.y,
      target_disk_center_z + pregrasp_clearance,
      q);


  // =========================================================
  // 5. PLACE
  // =========================================================

  auto place =
    makePoseStamped(
      stamp,
      "world",
      peg_b.x,
      peg_b.y,
      target_disk_center_z,
      q);


  // =========================================================
  // 6. RETREAT
  // =========================================================

  auto retreat =
    makePoseStamped(
      stamp,
      "world",
      peg_b.x,
      peg_b.y,
      target_disk_center_z + retreat_clearance,
      q);


  // =========================================================
  // PRINT ALL FULL POSES
  // =========================================================

  RCLCPP_INFO(
    node->get_logger(),
    "========================================");

  RCLCPP_INFO(
    node->get_logger(),
    "HANOI FULL POSE TARGETS");

  RCLCPP_INFO(
    node->get_logger(),
    "Example move: small A -> B");

  RCLCPP_INFO(
    node->get_logger(),
    "========================================");


  printPose(
    node->get_logger(),
    "PREGRASP",
    pregrasp);

  printPose(
    node->get_logger(),
    "GRASP",
    grasp);

  printPose(
    node->get_logger(),
    "LIFT",
    lift);

  printPose(
    node->get_logger(),
    "PREPLACE",
    preplace);

  printPose(
    node->get_logger(),
    "PLACE",
    place);

  printPose(
    node->get_logger(),
    "RETREAT",
    retreat);


  RCLCPP_INFO(
    node->get_logger(),
    "========================================");


  rclcpp::shutdown();

  return 0;
}
