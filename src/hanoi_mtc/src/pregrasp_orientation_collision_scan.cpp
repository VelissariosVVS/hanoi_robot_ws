#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_state/robot_state.hpp>

#include <moveit_msgs/srv/get_state_validity.hpp>

#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;


struct OrientationTest
{
  std::string name;
  double qx;
  double qy;
  double qz;
  double qw;
};


int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node =
    std::make_shared<rclcpp::Node>(
      "pregrasp_orientation_collision_scan",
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

  move_group.setEndEffectorLink("tool0");


  // ---------------------------------------------------------
  // Read current robot state
  // ---------------------------------------------------------

  RCLCPP_INFO(
    node->get_logger(),
    "Reading current robot state...");


  moveit::core::RobotStatePtr current_state =
    move_group.getCurrentState(5.0);


  if (!current_state)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Could not obtain current robot state.");

    executor.cancel();

    if (spin_thread.joinable())
      spin_thread.join();

    rclcpp::shutdown();
    return 1;
  }


  const moveit::core::JointModelGroup* joint_model_group =
    current_state->getJointModelGroup("arm");


  if (!joint_model_group)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "JointModelGroup 'arm' not found.");

    executor.cancel();

    if (spin_thread.joinable())
      spin_thread.join();

    rclcpp::shutdown();
    return 1;
  }


  // ---------------------------------------------------------
  // State validity service
  // ---------------------------------------------------------

  auto validity_client =
    node->create_client<
      moveit_msgs::srv::GetStateValidity>(
        "/check_state_validity");


  RCLCPP_INFO(
    node->get_logger(),
    "Waiting for /check_state_validity...");


  if (!validity_client->wait_for_service(5s))
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "/check_state_validity service unavailable.");

    executor.cancel();

    if (spin_thread.joinable())
      spin_thread.join();

    rclcpp::shutdown();
    return 1;
  }


  // ---------------------------------------------------------
  // PREGRASP position
  //
  // We deliberately use the original frame-based position:
  //
  // ring_small_frame:
  //   x = -0.0175
  //   y =  0
  //   z = +0.095
  //
  // ring_small_frame in base:
  //   x = 0.250
  //   y = -0.110
  //   z = 0.125
  //
  // Therefore:
  //
  // target in base:
  //   x = 0.1825
  //   y = -0.1100
  //   z = 0.2200
  // ---------------------------------------------------------

  const double target_x = 0.1825;
  const double target_y = -0.1100;
  const double target_z = 0.2200;


  const double s = std::sqrt(0.5);


  // ---------------------------------------------------------
  // Orientation candidates
  // ---------------------------------------------------------

  const std::vector<OrientationTest> orientations = {

    {
      "Identity",
      0.0,
      0.0,
      0.0,
      1.0
    },

    {
      "Rx +90",
      s,
      0.0,
      0.0,
      s
    },

    {
      "Rx -90",
      -s,
      0.0,
      0.0,
      s
    },

    {
      "Ry +90",
      0.0,
      s,
      0.0,
      s
    },

    {
      "Ry -90",
      0.0,
      -s,
      0.0,
      s
    },

    {
      "Rx 180",
      1.0,
      0.0,
      0.0,
      0.0
    },

    {
      "Ry 180",
      0.0,
      1.0,
      0.0,
      0.0
    }
  };


  RCLCPP_INFO(
    node->get_logger(),
    "========================================");

  RCLCPP_INFO(
    node->get_logger(),
    "PREGRASP ORIENTATION COLLISION SCAN");

  RCLCPP_INFO(
    node->get_logger(),
    "Target position:");

  RCLCPP_INFO(
    node->get_logger(),
    "x = %.4f",
    target_x);

  RCLCPP_INFO(
    node->get_logger(),
    "y = %.4f",
    target_y);

  RCLCPP_INFO(
    node->get_logger(),
    "z = %.4f",
    target_z);

  RCLCPP_INFO(
    node->get_logger(),
    "========================================");


  // ---------------------------------------------------------
  // Scan orientations
  // ---------------------------------------------------------

  for (const auto& orientation : orientations)
  {
    RCLCPP_INFO(
      node->get_logger(),
      "");

    RCLCPP_INFO(
      node->get_logger(),
      "----------------------------------------");

    RCLCPP_INFO(
      node->get_logger(),
      "Testing orientation: %s",
      orientation.name.c_str());


    geometry_msgs::msg::Pose target_pose;

    target_pose.position.x = target_x;
    target_pose.position.y = target_y;
    target_pose.position.z = target_z;

    target_pose.orientation.x = orientation.qx;
    target_pose.orientation.y = orientation.qy;
    target_pose.orientation.z = orientation.qz;
    target_pose.orientation.w = orientation.qw;


    // -------------------------------------------------------
    // Always start from the same current robot state
    // -------------------------------------------------------

    moveit::core::RobotState test_state(*current_state);


    // -------------------------------------------------------
    // IK
    // -------------------------------------------------------

    const bool ik_found =
      test_state.setFromIK(
        joint_model_group,
        target_pose,
        "tool0",
        1.0);


    if (!ik_found)
    {
      RCLCPP_WARN(
        node->get_logger(),
        "IK: FAIL");

      continue;
    }


    test_state.update();


    RCLCPP_INFO(
      node->get_logger(),
      "IK: PASS");


    // -------------------------------------------------------
    // Convert to ROS message
    // -------------------------------------------------------

    moveit_msgs::msg::RobotState robot_state_msg;

    moveit::core::robotStateToRobotStateMsg(
      test_state,
      robot_state_msg);


    // -------------------------------------------------------
    // Check validity against current PlanningScene
    // -------------------------------------------------------

    auto request =
      std::make_shared<
        moveit_msgs::srv::GetStateValidity::Request>();

    request->robot_state =
      robot_state_msg;

    request->group_name =
      "arm";


    auto future =
      validity_client->async_send_request(
        request);


    const auto status =
      future.wait_for(5s);


    if (status != std::future_status::ready)
    {
      RCLCPP_ERROR(
        node->get_logger(),
        "State validity request timed out.");

      continue;
    }


    const auto response =
      future.get();


    // -------------------------------------------------------
    // Print result
    // -------------------------------------------------------

    if (response->valid)
    {
      RCLCPP_INFO(
        node->get_logger(),
        "RESULT: VALID");

      RCLCPP_INFO(
        node->get_logger(),
        "No collision detected.");
    }
    else
    {
      RCLCPP_WARN(
        node->get_logger(),
        "RESULT: INVALID");

      RCLCPP_WARN(
        node->get_logger(),
        "Collision contacts: %zu",
        response->contacts.size());


      for (const auto& contact : response->contacts)
      {
        RCLCPP_WARN(
          node->get_logger(),
          "COLLISION: %s <-> %s",
          contact.contact_body_1.c_str(),
          contact.contact_body_2.c_str());
      }
    }
  }


  RCLCPP_INFO(
    node->get_logger(),
    "");

  RCLCPP_INFO(
    node->get_logger(),
    "========================================");

  RCLCPP_INFO(
    node->get_logger(),
    "ORIENTATION SCAN COMPLETE");

  RCLCPP_INFO(
    node->get_logger(),
    "========================================");


  // ---------------------------------------------------------
  // Shutdown
  // ---------------------------------------------------------

  executor.cancel();

  if (spin_thread.joinable())
    spin_thread.join();

  rclcpp::shutdown();

  return 0;
}
