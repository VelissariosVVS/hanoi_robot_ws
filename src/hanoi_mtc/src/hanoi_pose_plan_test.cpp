#include <memory>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>

#include <moveit/move_group_interface/move_group_interface.hpp>

#include <rclcpp/rclcpp.hpp>


int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node =
    std::make_shared<rclcpp::Node>(
      "hanoi_pose_plan_test",
      options);


  // MoveGroupInterface needs the node to spin while planning.
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);

  std::thread spin_thread(
    [&executor]()
    {
      executor.spin();
    });


  // =========================================================
  // MoveIt interface
  // =========================================================

  moveit::planning_interface::MoveGroupInterface move_group(
    node,
    "arm");

  move_group.setEndEffectorLink("tool0");

  move_group.setPlanningTime(10.0);

  move_group.setNumPlanningAttempts(10);


  // =========================================================
  // PREGRASP FULL POSE
  //
  // Small disk on Peg A:
  //
  // x = 0.20
  // y = -0.11
  //
  // Disk center:
  // z = 0.125
  //
  // Pregrasp:
  // z = 0.220
  //
  // Orientation:
  // Ry(+90 deg)
  // =========================================================

  geometry_msgs::msg::PoseStamped pregrasp;

  pregrasp.header.frame_id = "world";
  pregrasp.header.stamp = node->now();

  pregrasp.pose.position.x = 0.20;
  pregrasp.pose.position.y = -0.11;
  pregrasp.pose.position.z = 0.22;

  pregrasp.pose.orientation.x = 0.0;
  pregrasp.pose.orientation.y = 0.7071067811865476;
  pregrasp.pose.orientation.z = 0.0;
  pregrasp.pose.orientation.w = 0.7071067811865476;


  RCLCPP_INFO(
    node->get_logger(),
    "Planning to SMALL RING PREGRASP...");

  RCLCPP_INFO(
    node->get_logger(),
    "Target = [%.4f, %.4f, %.4f]",
    pregrasp.pose.position.x,
    pregrasp.pose.position.y,
    pregrasp.pose.position.z);


  // =========================================================
  // Set full pose target
  // =========================================================

  const bool target_set =
    move_group.setPoseTarget(
      pregrasp,
      "tool0");


  if (!target_set)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Failed to set PREGRASP pose target.");

    executor.cancel();

    if (spin_thread.joinable())
    {
      spin_thread.join();
    }

    rclcpp::shutdown();
    return 1;
  }


  // =========================================================
  // PLAN ONLY
  // =========================================================

  moveit::planning_interface::MoveGroupInterface::Plan plan;

  const bool success =
    static_cast<bool>(
      move_group.plan(plan));


  if (success)
  {
    RCLCPP_INFO(
      node->get_logger(),
      "========================================");

    RCLCPP_INFO(
      node->get_logger(),
      "PREGRASP PLAN: SUCCESS");

    RCLCPP_INFO(
      node->get_logger(),
      "No execution was requested.");

    RCLCPP_INFO(
      node->get_logger(),
      "========================================");
  }
  else
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "========================================");

    RCLCPP_ERROR(
      node->get_logger(),
      "PREGRASP PLAN: FAILED");

    RCLCPP_ERROR(
      node->get_logger(),
      "========================================");
  }


  move_group.clearPoseTargets();


  executor.cancel();

  if (spin_thread.joinable())
  {
    spin_thread.join();
  }

  rclcpp::shutdown();

  return success ? 0 : 1;
}
