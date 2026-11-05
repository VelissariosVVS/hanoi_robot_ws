#include <memory>
#include <thread>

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
    "mtc_home_test",
    options);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);

  std::thread spin_thread([&executor]() {
    executor.spin();
  });

  RCLCPP_INFO(
    node->get_logger(),
    "Creating MTC HOME test...");

  mtc::Task task;

  task.stages()->setName("myArm MTC HOME test");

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

  task.setProperty("group", arm_group);

  auto current_state =
    std::make_unique<mtc::stages::CurrentState>(
      "current_state");

  task.add(std::move(current_state));

  auto pipeline_planner =
    std::make_shared<mtc::solvers::PipelinePlanner>(node);

  auto move_home =
    std::make_unique<mtc::stages::MoveTo>(
      "move_to_home",
      pipeline_planner);

  move_home->setGroup(arm_group);
  move_home->setGoal("home");

  task.add(std::move(move_home));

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

  RCLCPP_INFO(
    node->get_logger(),
    "Planning CurrentState -> HOME...");

  const auto result = task.plan(1);

  if (!result)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "MTC HOME planning FAILED.");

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
    "MTC HOME planning PASSED.");

  if (!task.solutions().empty())
  {
    task.introspection().publishSolution(
      *task.solutions().front());

    RCLCPP_INFO(
      node->get_logger(),
      "Published the first MTC solution for introspection.");
  }

  executor.cancel();

  if (spin_thread.joinable())
  {
    spin_thread.join();
  }

  rclcpp::shutdown();

  return 0;
}
