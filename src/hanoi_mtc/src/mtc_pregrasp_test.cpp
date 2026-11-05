#include <memory>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>

namespace mtc = moveit::task_constructor;

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<rclcpp::Node>(
    "mtc_pregrasp_test",
    options);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);

  std::thread spin_thread([&executor]() {
    executor.spin();
  });

  RCLCPP_INFO(
    node->get_logger(),
    "Creating MTC PREGRASP test...");

  mtc::Task task;

  task.stages()->setName(
    "myArm Move 1 PREGRASP test");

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

  const std::string arm_group = "arm";
  const std::string tool_frame = "tool0";
  const std::string base_frame = "base";

  task.setProperty(
    "group",
    arm_group);

  // ---------------------------------------------------------
  // Stage 1: current robot state
  // ---------------------------------------------------------

  auto current_state =
    std::make_unique<mtc::stages::CurrentState>(
      "current_state");

  task.add(
    std::move(current_state));

  // ---------------------------------------------------------
  // Free-space planner
  // ---------------------------------------------------------

  auto pipeline_planner =
    std::make_shared<mtc::solvers::PipelinePlanner>(
      node);

  pipeline_planner->setPlannerId(
    "ompl",
    "RRTConnectkConfigDefault");

  // ---------------------------------------------------------
  // Move 1 PREGRASP pose
  // ---------------------------------------------------------

  geometry_msgs::msg::PoseStamped pregrasp_pose;

  pregrasp_pose.header.frame_id =
    base_frame;

  pregrasp_pose.pose.position.x =
    0.160;

  pregrasp_pose.pose.position.y =
    -0.150;

  pregrasp_pose.pose.position.z =
    0.075;

  pregrasp_pose.pose.orientation.x =
    0.0;

  pregrasp_pose.pose.orientation.y =
    0.7071067811865476;

  pregrasp_pose.pose.orientation.z =
    0.0;

  pregrasp_pose.pose.orientation.w =
    0.7071067811865476;

  RCLCPP_INFO(
    node->get_logger(),
    "PREGRASP target:");

  RCLCPP_INFO(
    node->get_logger(),
    "  x = %.4f",
    pregrasp_pose.pose.position.x);

  RCLCPP_INFO(
    node->get_logger(),
    "  y = %.4f",
    pregrasp_pose.pose.position.y);

  RCLCPP_INFO(
    node->get_logger(),
    "  z = %.4f",
    pregrasp_pose.pose.position.z);

  // ---------------------------------------------------------
  // Stage 2: CurrentState -> PREGRASP
  // ---------------------------------------------------------

  auto move_to_pregrasp =
    std::make_unique<mtc::stages::MoveTo>(
      "move_to_pregrasp",
      pipeline_planner);

  move_to_pregrasp->setGroup(
    arm_group);

  move_to_pregrasp->setIKFrame(
    tool_frame);

  move_to_pregrasp->setGoal(
    pregrasp_pose);

  // Give this specific planning stage up to 10 seconds.
  move_to_pregrasp->setTimeout(
    10.0);

  task.add(
    std::move(move_to_pregrasp));

  // ---------------------------------------------------------
  // Initialize task
  // ---------------------------------------------------------

  RCLCPP_INFO(
    node->get_logger(),
    "Initializing MTC task...");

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
    "Planning CurrentState -> PREGRASP...");

  const auto result =
    task.plan(1);

  if (!result)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "MTC PREGRASP planning FAILED.");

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
    "MTC PREGRASP planning PASSED.");

  if (!task.solutions().empty())
  {
    task.introspection().publishSolution(
      *task.solutions().front());

    RCLCPP_INFO(
      node->get_logger(),
      "Published the first MTC PREGRASP solution.");
  }

  executor.cancel();

  if (spin_thread.joinable())
  {
    spin_thread.join();
  }

  rclcpp::shutdown();

  return 0;
}
