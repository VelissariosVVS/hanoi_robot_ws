#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

#include <geometry_msgs/msg/pose_stamped.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <chrono>
#include <memory>
#include <string>
#include <vector>

using namespace std::chrono_literals;

struct OrientationTest
{
  std::string name;
  double roll;
  double pitch;
  double yaw;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>(
      "collision_aware_orientation_scan",
      rclcpp::NodeOptions()
          .automatically_declare_parameters_from_overrides(true));

  RCLCPP_INFO(node->get_logger(),
              "Starting collision-aware orientation scan...");

  // ----------------------------------------------------------
  // MoveIt
  // ----------------------------------------------------------

  static constexpr char PLANNING_GROUP[] = "arm_group";

  moveit::planning_interface::MoveGroupInterface move_group(
      node, PLANNING_GROUP);

  move_group.setPoseReferenceFrame("base");

  move_group.setPlanningTime(5.0);
  move_group.setNumPlanningAttempts(10);

  move_group.setMaxVelocityScalingFactor(0.15);
  move_group.setMaxAccelerationScalingFactor(0.15);

  move_group.setGoalPositionTolerance(0.005);
  move_group.setGoalOrientationTolerance(0.05);

  RCLCPP_INFO(
      node->get_logger(),
      "Planning frame: %s",
      move_group.getPlanningFrame().c_str());

  RCLCPP_INFO(
      node->get_logger(),
      "End effector: %s",
      move_group.getEndEffectorLink().c_str());

  // ----------------------------------------------------------
  // Fixed PREGRASP position
  // ----------------------------------------------------------

  const double x = 0.20;
  const double y = -0.11;
  const double z = 0.22;

  const double PI = 3.14159265358979323846;

  // ----------------------------------------------------------
  // Orientations
  // ----------------------------------------------------------

  std::vector<OrientationTest> tests = {

      {"Identity",
       0.0, 0.0, 0.0},

      {"Rx(+90)",
       PI / 2.0, 0.0, 0.0},

      {"Rx(-90)",
       -PI / 2.0, 0.0, 0.0},

      {"Ry(+90)",
       0.0, PI / 2.0, 0.0},

      {"Ry(-90)",
       0.0, -PI / 2.0, 0.0},

      {"Rx(180)",
       PI, 0.0, 0.0},

      {"Ry(180)",
       0.0, PI, 0.0}
  };

  std::vector<std::string> successful;

  // ----------------------------------------------------------
  // Scan
  // ----------------------------------------------------------

  for (const auto& test : tests)
  {
    RCLCPP_INFO(
        node->get_logger(),
        "\n==============================================");

    RCLCPP_INFO(
        node->get_logger(),
        "TESTING: %s",
        test.name.c_str());

    move_group.setStartStateToCurrentState();

    geometry_msgs::msg::PoseStamped target;

    target.header.frame_id = "base";
    target.header.stamp = node->now();

    target.pose.position.x = x;
    target.pose.position.y = y;
    target.pose.position.z = z;

    tf2::Quaternion q;

    q.setRPY(
        test.roll,
        test.pitch,
        test.yaw);

    q.normalize();

    target.pose.orientation = tf2::toMsg(q);

    RCLCPP_INFO(
        node->get_logger(),
        "XYZ = %.3f %.3f %.3f",
        x, y, z);

    RCLCPP_INFO(
        node->get_logger(),
        "Quaternion = %.4f %.4f %.4f %.4f",
        q.x(),
        q.y(),
        q.z(),
        q.w());

    move_group.setPoseTarget(target);

    moveit::planning_interface::MoveGroupInterface::Plan plan;

    bool success =
        static_cast<bool>(move_group.plan(plan));

    if (success)
    {
      RCLCPP_INFO(
          node->get_logger(),
          "SUCCESS -> %s",
          test.name.c_str());

      successful.push_back(test.name);
    }
    else
    {
      RCLCPP_WARN(
          node->get_logger(),
          "FAILED -> %s",
          test.name.c_str());
    }

    move_group.clearPoseTargets();

    rclcpp::sleep_for(500ms);
  }

  // ----------------------------------------------------------
  // Results
  // ----------------------------------------------------------

  RCLCPP_INFO(
      node->get_logger(),
      "\n==============================================");

  RCLCPP_INFO(
      node->get_logger(),
      "SCAN RESULTS");

  if (successful.empty())
  {
    RCLCPP_ERROR(
        node->get_logger(),
        "No orientation succeeded.");
  }
  else
  {
    for (const auto& name : successful)
    {
      RCLCPP_INFO(
          node->get_logger(),
          "VALID: %s",
          name.c_str());
    }
  }

  RCLCPP_INFO(
      node->get_logger(),
      "==============================================");

  rclcpp::shutdown();

  return 0;
}
