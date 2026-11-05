#include <chrono>
#include <future>
#include <memory>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/conversions.hpp>

#include <moveit_msgs/srv/get_position_ik.hpp>

#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;


int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);


  rclcpp::NodeOptions options;

  options.automatically_declare_parameters_from_overrides(
    true);


  auto node =
    std::make_shared<rclcpp::Node>(
      "collision_aware_ik_test",
      options);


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


  move_group.setEndEffectorLink(
    "tool0");


  // =========================================================
  // Current robot state
  // =========================================================

  RCLCPP_INFO(
    node->get_logger(),
    "Reading current robot state...");


  moveit::core::RobotStatePtr current_state =
    move_group.getCurrentState(
      5.0);


  if (!current_state)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Could not obtain current robot state.");

    executor.cancel();

    if (spin_thread.joinable())
    {
      spin_thread.join();
    }

    rclcpp::shutdown();

    return 1;
  }


  moveit_msgs::msg::RobotState current_state_msg;


  moveit::core::robotStateToRobotStateMsg(
    *current_state,
    current_state_msg);


  RCLCPP_INFO(
    node->get_logger(),
    "Current robot state received.");


  // =========================================================
  // Target pose
  //
  // Same PREGRASP pose as before:
  //
  // ring_small_frame:
  //
  // x = -0.0175
  // y = 0
  // z = +0.095
  //
  // Equivalent in base/world:
  //
  // x = 0.2325
  // y = -0.1100
  // z = 0.2200
  //
  // Orientation:
  // Ry(+90 deg)
  // =========================================================

  geometry_msgs::msg::PoseStamped target_pose;


  target_pose.header.frame_id =
    "world";

  target_pose.header.stamp =
    node->now();


  target_pose.pose.position.x =
    0.2000;

  target_pose.pose.position.y =
    -0.1100;

  target_pose.pose.position.z =
    0.2200;


  target_pose.pose.orientation.x =
    0.0;

  target_pose.pose.orientation.y =
    0.7071067811865476;

  target_pose.pose.orientation.z =
    0.0;

  target_pose.pose.orientation.w =
    0.7071067811865476;


  // =========================================================
  // /compute_ik client
  // =========================================================

  auto ik_client =
    node->create_client<
      moveit_msgs::srv::GetPositionIK>(
        "/compute_ik");


  RCLCPP_INFO(
    node->get_logger(),
    "Waiting for /compute_ik...");


  if (!ik_client->wait_for_service(
        5s))
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "/compute_ik service unavailable.");

    executor.cancel();

    if (spin_thread.joinable())
    {
      spin_thread.join();
    }

    rclcpp::shutdown();

    return 1;
  }


  // =========================================================
  // Build collision-aware IK request
  // =========================================================

  auto request =
    std::make_shared<
      moveit_msgs::srv::GetPositionIK::Request>();


  request->ik_request.group_name =
    "arm";


  request->ik_request.ik_link_name =
    "tool0";


  request->ik_request.pose_stamped =
    target_pose;


  request->ik_request.robot_state =
    current_state_msg;


  // ---------------------------------------------------------
  // THIS IS THE IMPORTANT PART
  //
  // false:
  //   IK only, collisions may exist.
  //
  // true:
  //   collision-aware IK.
  //
  // MoveIt checks candidate IK solutions against the
  // current PlanningScene.
  // ---------------------------------------------------------

  request->ik_request.avoid_collisions =
    true;


  // Give the IK search some time to explore solutions.
  request->ik_request.timeout.sec =
    5;

  request->ik_request.timeout.nanosec =
    0;


  RCLCPP_INFO(
    node->get_logger(),
    "Requesting COLLISION-AWARE IK...");


  RCLCPP_INFO(
    node->get_logger(),
    "Target:");

  RCLCPP_INFO(
    node->get_logger(),
    "  x = %.4f",
    target_pose.pose.position.x);

  RCLCPP_INFO(
    node->get_logger(),
    "  y = %.4f",
    target_pose.pose.position.y);

  RCLCPP_INFO(
    node->get_logger(),
    "  z = %.4f",
    target_pose.pose.position.z);


  // =========================================================
  // Send request
  // =========================================================

  auto future =
    ik_client->async_send_request(
      request);


  const auto status =
    future.wait_for(
      10s);


  if (status !=
      std::future_status::ready)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Collision-aware IK request timed out.");

    executor.cancel();

    if (spin_thread.joinable())
    {
      spin_thread.join();
    }

    rclcpp::shutdown();

    return 1;
  }


  const auto response =
    future.get();


  // =========================================================
  // Result
  // =========================================================

  if (
    response->error_code.val ==
    moveit_msgs::msg::MoveItErrorCodes::SUCCESS
  )
  {
    RCLCPP_INFO(
      node->get_logger(),
      "========================================");

    RCLCPP_INFO(
      node->get_logger(),
      "COLLISION-AWARE IK: SUCCESS");

    RCLCPP_INFO(
      node->get_logger(),
      "MoveIt found a collision-free IK solution.");

    RCLCPP_INFO(
      node->get_logger(),
      "========================================");


    const auto& names =
      response->solution.joint_state.name;

    const auto& positions =
      response->solution.joint_state.position;


    for (
      std::size_t i = 0;
      i < names.size() &&
      i < positions.size();
      ++i)
    {
      RCLCPP_INFO(
        node->get_logger(),
        "%s = %.6f",
        names[i].c_str(),
        positions[i]);
    }
  }
  else
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "========================================");

    RCLCPP_ERROR(
      node->get_logger(),
      "COLLISION-AWARE IK: FAILED");

    RCLCPP_ERROR(
      node->get_logger(),
      "MoveIt error code: %d",
      response->error_code.val);

    RCLCPP_ERROR(
      node->get_logger(),
      "No collision-free IK solution was found for this pose.");

    RCLCPP_ERROR(
      node->get_logger(),
      "========================================");
  }


  // =========================================================
  // Shutdown
  // =========================================================

  executor.cancel();


  if (spin_thread.joinable())
  {
    spin_thread.join();
  }


  rclcpp::shutdown();

  return 0;
}
