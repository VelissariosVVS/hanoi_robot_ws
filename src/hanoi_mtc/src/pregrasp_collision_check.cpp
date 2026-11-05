#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_state/robot_state.hpp>

#include <moveit_msgs/srv/get_state_validity.hpp>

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
      "pregrasp_collision_check",
      options);


  rclcpp::executors::MultiThreadedExecutor executor;

  executor.add_node(node);


  std::thread spin_thread(
    [&executor]()
    {
      executor.spin();
    });


  // ---------------------------------------------------------
  // MoveIt interface
  // ---------------------------------------------------------

  moveit::planning_interface::MoveGroupInterface move_group(
    node,
    "arm");


  move_group.setEndEffectorLink(
    "tool0");


  // ---------------------------------------------------------
  // Frame-based PREGRASP pose
  //
  // This is the same frame-relative pose that previously
  // passed in the standalone PREGRASP test.
  // ---------------------------------------------------------

  geometry_msgs::msg::PoseStamped target_pose;

  target_pose.header.frame_id =
    "ring_small_frame";

  target_pose.header.stamp =
    node->now();


  target_pose.pose.position.x =
    -0.0175;

  target_pose.pose.position.y =
    0.0;

  target_pose.pose.position.z =
    0.095;


  target_pose.pose.orientation.x =
    0.0;

  target_pose.pose.orientation.y =
    0.7071067811865476;

  target_pose.pose.orientation.z =
    0.0;

  target_pose.pose.orientation.w =
    0.7071067811865476;


  RCLCPP_INFO(
    node->get_logger(),
    "PREGRASP target:");

  RCLCPP_INFO(
    node->get_logger(),
    "  frame = %s",
    target_pose.header.frame_id.c_str());

  RCLCPP_INFO(
    node->get_logger(),
    "  local x = %.4f",
    target_pose.pose.position.x);

  RCLCPP_INFO(
    node->get_logger(),
    "  local y = %.4f",
    target_pose.pose.position.y);

  RCLCPP_INFO(
    node->get_logger(),
    "  local z = %.4f",
    target_pose.pose.position.z);


  // ---------------------------------------------------------
  // Read current robot state
  //
  // Jazzy API:
  //
  // RobotStatePtr getCurrentState(double wait) const
  // ---------------------------------------------------------

  RCLCPP_INFO(
    node->get_logger(),
    "Reading current robot state...");


  moveit::core::RobotStatePtr robot_state =
    move_group.getCurrentState(
      5.0);


  if (!robot_state)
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


  RCLCPP_INFO(
    node->get_logger(),
    "Current robot state received.");


  // ---------------------------------------------------------
  // Get arm JointModelGroup
  // ---------------------------------------------------------

  const moveit::core::JointModelGroup* joint_model_group =
    robot_state->getJointModelGroup(
      "arm");


  if (!joint_model_group)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "JointModelGroup 'arm' not found.");

    executor.cancel();

    if (spin_thread.joinable())
    {
      spin_thread.join();
    }

    rclcpp::shutdown();

    return 1;
  }


  // ---------------------------------------------------------
  // First verify that MoveGroupInterface can resolve the
  // frame-based target.
  //
  // This uses TF:
  //
  // ring_small_frame
  //        ↓
  // base
  // ---------------------------------------------------------



  // ---------------------------------------------------------
  // For the collision validity request we explicitly build
  // the equivalent pose in the base frame.
  //
  // ring_small_frame in base:
  //
  // x = 0.250
  // y = -0.110
  // z = 0.125
  //
  // local PREGRASP offset:
  //
  // x = -0.0175
  // y =  0
  // z = +0.095
  //
  // Equivalent base pose:
  //
  // x = 0.2325
  // y = -0.1100
  // z = 0.2200
  // ---------------------------------------------------------

  geometry_msgs::msg::Pose target_pose_base;

  target_pose_base.position.x =
    0.2325;

  target_pose_base.position.y =
    -0.1100;

  target_pose_base.position.z =
    0.2200;


  target_pose_base.orientation.x =
    0.0;

  target_pose_base.orientation.y =
    0.7071067811865476;

  target_pose_base.orientation.z =
    0.0;

  target_pose_base.orientation.w =
    0.7071067811865476;


  // ---------------------------------------------------------
  // Compute IK directly on RobotState
  // ---------------------------------------------------------

  RCLCPP_INFO(
    node->get_logger(),
    "Computing IK on RobotState...");


  const bool ik_found =
    robot_state->setFromIK(
      joint_model_group,
      target_pose_base,
      "tool0",
      1.0);


  if (!ik_found)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "RobotState::setFromIK() failed.");

    executor.cancel();

    if (spin_thread.joinable())
    {
      spin_thread.join();
    }

    rclcpp::shutdown();

    return 1;
  }


  robot_state->update();


  RCLCPP_INFO(
    node->get_logger(),
    "IK solution found.");


  // ---------------------------------------------------------
  // Convert target RobotState into ROS message
  // ---------------------------------------------------------

  moveit_msgs::msg::RobotState robot_state_msg;


  moveit::core::robotStateToRobotStateMsg(
    *robot_state,
    robot_state_msg);


  // ---------------------------------------------------------
  // Ask move_group whether this state is valid in the
  // CURRENT PlanningScene.
  //
  // This includes:
  //   - robot self-collision
  //   - Hanoi board
  //   - pegs
  //   - rings
  // ---------------------------------------------------------

  auto client =
    node->create_client<
      moveit_msgs::srv::GetStateValidity>(
        "/check_state_validity");


  RCLCPP_INFO(
    node->get_logger(),
    "Waiting for /check_state_validity...");


  if (!client->wait_for_service(5s))
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "/check_state_validity service unavailable.");

    executor.cancel();

    if (spin_thread.joinable())
    {
      spin_thread.join();
    }

    rclcpp::shutdown();

    return 1;
  }


  auto request =
    std::make_shared<
      moveit_msgs::srv::GetStateValidity::Request>();


  request->robot_state =
    robot_state_msg;

  request->group_name =
    "arm";


  auto future =
    client->async_send_request(
      request);


  const auto status =
    future.wait_for(
      5s);


  if (status != std::future_status::ready)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "State validity request timed out.");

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


  // ---------------------------------------------------------
  // Print collision diagnosis
  // ---------------------------------------------------------

  if (response->valid)
  {
    RCLCPP_INFO(
      node->get_logger(),
      "PREGRASP state is VALID.");

    RCLCPP_INFO(
      node->get_logger(),
      "No collision detected.");
  }
  else
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "PREGRASP state is INVALID.");

    RCLCPP_ERROR(
      node->get_logger(),
      "Collision contacts found: %zu",
      response->contacts.size());


    if (response->contacts.empty())
    {
      RCLCPP_ERROR(
        node->get_logger(),
        "State is invalid, but no explicit collision contacts were returned.");
    }


    for (const auto& contact : response->contacts)
    {
      RCLCPP_ERROR(
        node->get_logger(),
        "COLLISION: %s <-> %s",
        contact.contact_body_1.c_str(),
        contact.contact_body_2.c_str());
    }
  }


  // ---------------------------------------------------------
  // Shutdown
  // ---------------------------------------------------------

  executor.cancel();


  if (spin_thread.joinable())
  {
    spin_thread.join();
  }


  rclcpp::shutdown();

  return 0;
}
