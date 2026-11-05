#include <chrono>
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


struct OrientationCandidate
{
  std::string name;

  double qx;
  double qy;
  double qz;
  double qw;
};


struct ValidCandidate
{
  std::string orientation;

  double x_offset;
  double z_offset;

  double x;
  double y;
  double z;
};


int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);


  rclcpp::NodeOptions options;

  options.automatically_declare_parameters_from_overrides(
    true);


  auto node =
    std::make_shared<rclcpp::Node>(
      "pregrasp_offset_scan",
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
  // RING SMALL POSITION IN BASE
  // =========================================================
  //
  // base
  //   -> hanoi_board_frame
  //
  // board:
  // x = 0.20
  // y = 0.00
  // z = 0.10
  //
  // peg A:
  // y = -0.11
  //
  // ring_small center:
  // z = +0.025 relative to peg A
  //
  // Therefore:
  //
  // ring_small_frame:
  //
  // x =  0.200
  // y = -0.110
  // z =  0.125
  // =========================================================

  const double ring_x =
    0.200;

  const double ring_y =
    -0.110;

  const double ring_z =
    0.125;


  // =========================================================
  // X OFFSET SCAN
  // =========================================================
  //
  // Negative X means moving the tool toward the robot.
  //
  // Previous candidate:
  //
  // -0.0175
  //
  // was too close to peg A.
  //
  // We now systematically move farther away.
  // =========================================================

  const std::vector<double> x_offsets = {

    -0.0175,
    -0.0225,
    -0.0275,
    -0.0325,
    -0.0375,
    -0.0425,
    -0.0475,
    -0.0525

  };


  // =========================================================
  // Z OFFSET SCAN
  // =========================================================
  //
  // Height above ring center.
  //
  // Original:
  //
  // +0.095 m
  //
  // We test slightly higher pregrasp positions too.
  // =========================================================

  const std::vector<double> z_offsets = {

    0.095,
    0.105,
    0.115,
    0.125,
    0.135

  };


  // =========================================================
  // ORIENTATIONS
  // =========================================================
  //
  // We only use orientations that already produced IK PASS
  // in the previous orientation scan.
  // =========================================================

  const std::vector<OrientationCandidate> orientations = {

    {
      "Identity",

      0.0,
      0.0,
      0.0,
      1.0
    },

    {
      "Ry(+90)",

      0.0,
      0.7071067811865476,
      0.0,
      0.7071067811865476
    }

  };


  std::vector<ValidCandidate>
    valid_candidates;


  // =========================================================
  // SCAN INFO
  // =========================================================

  RCLCPP_INFO(
    node->get_logger(),
    "========================================");

  RCLCPP_INFO(
    node->get_logger(),
    "SYSTEMATIC PREGRASP OFFSET SCAN");

  RCLCPP_INFO(
    node->get_logger(),
    "Ring position:");

  RCLCPP_INFO(
    node->get_logger(),
    "x = %.4f",
    ring_x);

  RCLCPP_INFO(
    node->get_logger(),
    "y = %.4f",
    ring_y);

  RCLCPP_INFO(
    node->get_logger(),
    "z = %.4f",
    ring_z);

  RCLCPP_INFO(
    node->get_logger(),
    "========================================");


  // =========================================================
  // SCAN
  // =========================================================

  for (const auto& orientation : orientations)
  {
    RCLCPP_INFO(
      node->get_logger(),
      "========================================");

    RCLCPP_INFO(
      node->get_logger(),
      "ORIENTATION: %s",
      orientation.name.c_str());

    RCLCPP_INFO(
      node->get_logger(),
      "========================================");


    for (const double z_offset : z_offsets)
    {
      for (const double x_offset : x_offsets)
      {
        const double target_x =
          ring_x +
          x_offset;

        const double target_y =
          ring_y;

        const double target_z =
          ring_z +
          z_offset;


        RCLCPP_INFO(
          node->get_logger(),
          "----------------------------------------");

        RCLCPP_INFO(
          node->get_logger(),
          "Testing:");

        RCLCPP_INFO(
          node->get_logger(),
          "orientation = %s",
          orientation.name.c_str());

        RCLCPP_INFO(
          node->get_logger(),
          "x offset = %.4f",
          x_offset);

        RCLCPP_INFO(
          node->get_logger(),
          "z offset = %.4f",
          z_offset);

        RCLCPP_INFO(
          node->get_logger(),
          "base target = [%.4f, %.4f, %.4f]",
          target_x,
          target_y,
          target_z);


        geometry_msgs::msg::Pose
          target_pose;


        target_pose.position.x =
          target_x;

        target_pose.position.y =
          target_y;

        target_pose.position.z =
          target_z;


        target_pose.orientation.x =
          orientation.qx;

        target_pose.orientation.y =
          orientation.qy;

        target_pose.orientation.z =
          orientation.qz;

        target_pose.orientation.w =
          orientation.qw;


        // -----------------------------------------------------
        // Reset to current robot state
        // -----------------------------------------------------

        moveit::core::RobotState
          test_state(
            *current_state);


        // -----------------------------------------------------
        // IK
        // -----------------------------------------------------

        const bool ik_found =
          test_state.setFromIK(
            joint_model_group,
            target_pose,
            "tool0",
            0.5);


        if (!ik_found)
        {
          RCLCPP_WARN(
            node->get_logger(),
            "RESULT: IK FAIL");

          continue;
        }


        test_state.update();


        RCLCPP_INFO(
          node->get_logger(),
          "IK: PASS");


        // -----------------------------------------------------
        // Convert state
        // -----------------------------------------------------

        moveit_msgs::msg::RobotState
          robot_state_msg;


        moveit::core::robotStateToRobotStateMsg(
          test_state,
          robot_state_msg);


        // -----------------------------------------------------
        // Collision / validity check
        // -----------------------------------------------------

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

          continue;
        }


        const auto response =
          future.get();


        // -----------------------------------------------------
        // VALID
        // -----------------------------------------------------

        if (response->valid)
        {
          RCLCPP_INFO(
            node->get_logger(),
            "RESULT: VALID");


          valid_candidates.push_back(
            {
              orientation.name,

              x_offset,
              z_offset,

              target_x,
              target_y,
              target_z
            });
        }

        // -----------------------------------------------------
        // INVALID
        // -----------------------------------------------------

        else
        {
          RCLCPP_WARN(
            node->get_logger(),
            "RESULT: INVALID");

          RCLCPP_WARN(
            node->get_logger(),
            "Collision contacts: %zu",
            response->contacts.size());


          for (const auto& contact :
               response->contacts)
          {
            RCLCPP_WARN(
              node->get_logger(),
              "COLLISION: %s <-> %s",
              contact.contact_body_1.c_str(),
              contact.contact_body_2.c_str());
          }
        }
      }
    }
  }


  // =========================================================
  // FINAL RESULTS
  // =========================================================

  RCLCPP_INFO(
    node->get_logger(),
    "========================================");

  RCLCPP_INFO(
    node->get_logger(),
    "SCAN COMPLETE");

  RCLCPP_INFO(
    node->get_logger(),
    "Valid candidates: %zu",
    valid_candidates.size());


  if (valid_candidates.empty())
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "NO VALID PREGRASP FOUND.");
  }
  else
  {
    RCLCPP_INFO(
      node->get_logger(),
      "VALID PREGRASP CANDIDATES:");

    for (const auto& candidate :
         valid_candidates)
    {
      RCLCPP_INFO(
        node->get_logger(),
        "%s | local x=%.4f | local z=%.4f | base=[%.4f, %.4f, %.4f]",
        candidate.orientation.c_str(),
        candidate.x_offset,
        candidate.z_offset,
        candidate.x,
        candidate.y,
        candidate.z);
    }


    // -------------------------------------------------------
    // For now, select the first valid candidate.
    //
    // Later we can score them by:
    //
    // - distance from current joint configuration
    // - clearance
    // - manipulability
    // - Cartesian descend feasibility
    // -------------------------------------------------------

    const auto& best =
      valid_candidates.front();


    RCLCPP_INFO(
      node->get_logger(),
      "========================================");

    RCLCPP_INFO(
      node->get_logger(),
      "FIRST VALID PREGRASP:");

    RCLCPP_INFO(
      node->get_logger(),
      "orientation = %s",
      best.orientation.c_str());

    RCLCPP_INFO(
      node->get_logger(),
      "local x = %.4f",
      best.x_offset);

    RCLCPP_INFO(
      node->get_logger(),
      "local z = %.4f",
      best.z_offset);

    RCLCPP_INFO(
      node->get_logger(),
      "base XYZ = [%.4f, %.4f, %.4f]",
      best.x,
      best.y,
      best.z);

    RCLCPP_INFO(
      node->get_logger(),
      "========================================");
  }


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
