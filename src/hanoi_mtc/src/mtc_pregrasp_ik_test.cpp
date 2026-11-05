#include <memory>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/task.h>

namespace mtc = moveit::task_constructor;


int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;

  options.automatically_declare_parameters_from_overrides(
    true);

  auto node =
    std::make_shared<rclcpp::Node>(
      "mtc_pregrasp_ik_test",
      options);


  rclcpp::executors::MultiThreadedExecutor executor;

  executor.add_node(node);


  std::thread spin_thread(
    [&executor]()
    {
      executor.spin();
    });


  RCLCPP_INFO(
    node->get_logger(),
    "Creating frame-based PREGRASP test...");


  mtc::Task task;

  task.stages()->setName(
    "Frame-based PREGRASP test");


  try
  {
    task.loadRobotModel(node);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Failed to load robot model: %s",
      e.what());

    executor.cancel();

    if (spin_thread.joinable())
    {
      spin_thread.join();
    }

    rclcpp::shutdown();

    return 1;
  }


  const std::string arm_group =
    "arm";

  const std::string tool_frame =
    "tool0";


  task.setProperty(
    "group",
    arm_group);

  task.setProperty(
    "ik_frame",
    tool_frame);


  // ---------------------------------------------------------
  // Planner
  // ---------------------------------------------------------

  auto pipeline_planner =
    std::make_shared<mtc::solvers::PipelinePlanner>(
      node);


  // ---------------------------------------------------------
  // Stage 1: Current state
  // ---------------------------------------------------------

  auto current_state =
    std::make_unique<mtc::stages::CurrentState>(
      "current state");

  task.add(
    std::move(current_state));


  // ---------------------------------------------------------
  // Stage 2:
  // PREGRASP expressed RELATIVE to ring_small_frame.
  //
  // ring_small_frame is at:
  //
  //   base coordinates:
  //   x = 0.250
  //   y = -0.110
  //   z = 0.125
  //
  // We no longer write those global coordinates here.
  //
  // Instead:
  //
  // x = -0.0175
  //     move 17.5 mm toward the robot
  //
  // y = 0
  //
  // z = +0.095
  //     move 95 mm above the ring
  //
  // Equivalent global target:
  //
  // x = 0.2325
  // y = -0.1100
  // z = 0.2200
  //
  // But the planner now derives that through TF.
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
    0.145;


  // Keep the orientation that our orientation scan showed
  // is kinematically valid:
  //
  // Ry(+90 deg)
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
    "PREGRASP expressed in ring_small_frame:");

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
  // MoveTo
  //
  // MoveIt should transform:
  //
  // ring_small_frame
  //        ↓
  // base
  //
  // automatically through TF.
  // ---------------------------------------------------------

  auto move_to_target =
    std::make_unique<mtc::stages::MoveTo>(
      "move to frame-based PREGRASP",
      pipeline_planner);


  move_to_target->setGroup(
    arm_group);

  move_to_target->setIKFrame(
    tool_frame);

  move_to_target->setGoal(
    target_pose);


  task.add(
    std::move(move_to_target));


  // ---------------------------------------------------------
  // Initialize
  // ---------------------------------------------------------

  try
  {
    task.init();
  }
  catch (const mtc::InitStageException& e)
  {
    RCLCPP_ERROR_STREAM(
      node->get_logger(),
      "MTC initialization failed:\n"
        << e);

    executor.cancel();

    if (spin_thread.joinable())
    {
      spin_thread.join();
    }

    rclcpp::shutdown();

    return 1;
  }


  // ---------------------------------------------------------
  // Plan
  // ---------------------------------------------------------

  RCLCPP_INFO(
    node->get_logger(),
    "Testing frame-based PREGRASP planning...");


  const auto result =
    task.plan(
      20);


  if (!result)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Frame-based PREGRASP test FAILED.");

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
    "Frame-based PREGRASP test PASSED.");

  RCLCPP_INFO(
    node->get_logger(),
    "Solutions found: %zu",
    task.solutions().size());


  if (!task.solutions().empty())
  {
    task.introspection().publishSolution(
      *task.solutions().front());

    RCLCPP_INFO(
      node->get_logger(),
      "Published first solution for RViz.");
  }


  executor.cancel();

  if (spin_thread.joinable())
  {
    spin_thread.join();
  }

  rclcpp::shutdown();

  return 0;
}
