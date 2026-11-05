#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include <geometry_msgs/msg/pose.hpp>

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
      "pregrasp_cartesian_descend_test",
      options);


  rclcpp::executors::MultiThreadedExecutor executor;

  executor.add_node(node);


  std::thread spin_thread(
    [&executor]()
    {
      executor.spin();
    });


  // =========================================================
  // MOVEIT INTERFACE
  // =========================================================

  moveit::planning_interface::MoveGroupInterface move_group(
    node,
    "arm");


  move_group.setEndEffectorLink(
    "tool0");


  // =========================================================
  // CURRENT ROBOT STATE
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


  const moveit::core::JointModelGroup* joint_model_group =
    current_state->getJointModelGroup(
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


  // =========================================================
  // STATE VALIDITY SERVICE
  // =========================================================

  auto validity_client =
    node->create_client<
      moveit_msgs::srv::GetStateValidity>(
        "/check_state_validity");


  RCLCPP_INFO(
    node->get_logger(),
    "Waiting for /check_state_validity...");


  if (!validity_client->wait_for_service(
        5s))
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


  // =========================================================
  // RING SMALL POSITION
  // =========================================================
  //
  // ring_small_frame in base:
  //
  // x =  0.200
  // y = -0.110
  // z =  0.125
  //
  // Valid PREGRASP found by previous scan:
  //
  // local x = -0.0325
  // local y =  0.0000
  // local z = +0.0950
  //
  // orientation = Identity
  //
  // Therefore initial tool0 target:
  //
  // base XYZ:
  //
  // x = 0.1675
  // y = -0.1100
  // z = 0.2200
  // =========================================================

  const double ring_x =
    0.200;

  const double ring_y =
    -0.110;

  const double ring_z =
    0.125;


  const double local_x =
    -0.0325;


  const double target_x =
    ring_x + local_x;

  const double target_y =
    ring_y;


  // =========================================================
  // DESCENT PARAMETERS
  // =========================================================
  //
  // Start:
  //
  // local z = +0.095 m
  //
  // Finish test:
  //
  // local z = +0.010 m
  //
  // Step:
  //
  // 5 mm
  //
  // This means we test:
  //
  // 95 mm
  // 90 mm
  // 85 mm
  // ...
  // 15 mm
  // 10 mm
  //
  // above the ring center.
  // =========================================================

  const double start_local_z =
    0.095;

  const double end_local_z =
    0.010;

  const double step =
    0.005;


  // =========================================================
  // ORIENTATION
  // =========================================================
  //
  // Identity was one of our collision-free pregrasp
  // solutions.
  // =========================================================

  geometry_msgs::msg::Pose target_pose;

  target_pose.position.x =
    target_x;

  target_pose.position.y =
    target_y;


  target_pose.orientation.x =
    0.0;

  target_pose.orientation.y =
    0.0;

  target_pose.orientation.z =
    0.0;

  target_pose.orientation.w =
    1.0;


  // =========================================================
  // START STATE FOR CONTINUOUS IK
  // =========================================================
  //
  // IMPORTANT:
  //
  // We do NOT reset to current_state for every point.
  //
  // After each valid IK point, that solution becomes the seed
  // for the next lower point.
  //
  // This encourages a continuous Cartesian branch.
  // =========================================================

  moveit::core::RobotState test_state(
    *current_state);


  RCLCPP_INFO(
    node->get_logger(),
    "========================================");

  RCLCPP_INFO(
    node->get_logger(),
    "CARTESIAN DESCEND FEASIBILITY TEST");

  RCLCPP_INFO(
    node->get_logger(),
    "Fixed target X = %.4f",
    target_x);

  RCLCPP_INFO(
    node->get_logger(),
    "Fixed target Y = %.4f",
    target_y);

  RCLCPP_INFO(
    node->get_logger(),
    "Orientation = Identity");

  RCLCPP_INFO(
    node->get_logger(),
    "Start local Z = %.4f",
    start_local_z);

  RCLCPP_INFO(
    node->get_logger(),
    "End local Z = %.4f",
    end_local_z);

  RCLCPP_INFO(
    node->get_logger(),
    "Step = %.4f",
    step);

  RCLCPP_INFO(
    node->get_logger(),
    "========================================");


  bool complete_path_valid =
    true;

  double lowest_valid_local_z =
    start_local_z;


  // =========================================================
  // DESCEND
  // =========================================================

  for (
    double local_z = start_local_z;
    local_z >= end_local_z - 1e-9;
    local_z -= step)
  {
    const double target_z =
      ring_z + local_z;


    target_pose.position.z =
      target_z;


    RCLCPP_INFO(
      node->get_logger(),
      "----------------------------------------");

    RCLCPP_INFO(
      node->get_logger(),
      "Testing local z = %.4f m",
      local_z);

    RCLCPP_INFO(
      node->get_logger(),
      "Base target = [%.4f, %.4f, %.4f]",
      target_x,
      target_y,
      target_z);


    // -------------------------------------------------------
    // Copy previous state.
    //
    // Only commit the new IK solution if this point is valid.
    // -------------------------------------------------------

    moveit::core::RobotState candidate_state(
      test_state);


    // -------------------------------------------------------
    // IK
    // -------------------------------------------------------

    const bool ik_found =
      candidate_state.setFromIK(
        joint_model_group,
        target_pose,
        "tool0",
        0.5);


    if (!ik_found)
    {
      RCLCPP_ERROR(
        node->get_logger(),
        "IK FAIL at local z = %.4f",
        local_z);


      complete_path_valid =
        false;

      break;
    }


    candidate_state.update();


    RCLCPP_INFO(
      node->get_logger(),
      "IK: PASS");


    // -------------------------------------------------------
    // Convert candidate RobotState to message
    // -------------------------------------------------------

    moveit_msgs::msg::RobotState
      robot_state_msg;


    moveit::core::robotStateToRobotStateMsg(
      candidate_state,
      robot_state_msg);


    // -------------------------------------------------------
    // Collision validity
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
      future.wait_for(
        5s);


    if (status !=
        std::future_status::ready)
    {
      RCLCPP_ERROR(
        node->get_logger(),
        "State validity request timed out.");


      complete_path_valid =
        false;

      break;
    }


    const auto response =
      future.get();


    // -------------------------------------------------------
    // Invalid point
    // -------------------------------------------------------

    if (!response->valid)
    {
      RCLCPP_ERROR(
        node->get_logger(),
        "COLLISION at local z = %.4f",
        local_z);


      RCLCPP_ERROR(
        node->get_logger(),
        "Collision contacts: %zu",
        response->contacts.size());


      for (const auto& contact :
           response->contacts)
      {
        RCLCPP_ERROR(
          node->get_logger(),
          "COLLISION: %s <-> %s",
          contact.contact_body_1.c_str(),
          contact.contact_body_2.c_str());
      }


      complete_path_valid =
        false;

      break;
    }


    // -------------------------------------------------------
    // Point valid
    // -------------------------------------------------------

    RCLCPP_INFO(
      node->get_logger(),
      "RESULT: VALID");


    lowest_valid_local_z =
      local_z;


    // -------------------------------------------------------
    // Commit this solution.
    //
    // The next point will use this configuration as its seed.
    // -------------------------------------------------------

    test_state =
      candidate_state;
  }


  // =========================================================
  // RESULT
  // =========================================================

  RCLCPP_INFO(
    node->get_logger(),
    "========================================");

  RCLCPP_INFO(
    node->get_logger(),
    "DESCEND TEST COMPLETE");


  if (complete_path_valid)
  {
    RCLCPP_INFO(
      node->get_logger(),
      "FULL DESCEND PATH VALID");

    RCLCPP_INFO(
      node->get_logger(),
      "Reached local z = %.4f m",
      end_local_z);

    RCLCPP_INFO(
      node->get_logger(),
      "Final base XYZ = [%.4f, %.4f, %.4f]",
      target_x,
      target_y,
      ring_z + end_local_z);
  }
  else
  {
    RCLCPP_WARN(
      node->get_logger(),
      "FULL DESCEND PATH NOT VALID");

    RCLCPP_INFO(
      node->get_logger(),
      "Lowest collision-free local z reached: %.4f m",
      lowest_valid_local_z);

    RCLCPP_INFO(
      node->get_logger(),
      "Lowest collision-free base z: %.4f m",
      ring_z + lowest_valid_local_z);
  }


  RCLCPP_INFO(
    node->get_logger(),
    "========================================");


  // =========================================================
  // SHUTDOWN
  // =========================================================

  executor.cancel();


  if (spin_thread.joinable())
  {
    spin_thread.join();
  }


  rclcpp::shutdown();

  return 0;
}
