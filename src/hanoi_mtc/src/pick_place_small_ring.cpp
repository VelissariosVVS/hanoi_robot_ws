#include <chrono>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>

#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/task.h>

#include <moveit_msgs/msg/move_it_error_codes.hpp>

#include <rclcpp/rclcpp.hpp>


namespace mtc = moveit::task_constructor;

using namespace std::chrono_literals;


// =========================================================
// Hanoi move description
// =========================================================

struct HanoiMove
{
  std::string ring;
  std::string source_frame;
  std::string destination_frame;

  double source_z;
  double destination_z;
};


// =========================================================
// Plan + execute approach to one side target
//
// OMPL:
//   current state -> pre-target
//
// Cartesian:
//   pre-target -> side target
//
// Target position relative to peg frame:
//   x = -0.040 m
//   y =  0
//   z = ring center height
// =========================================================

bool approachTarget(
  const rclcpp::Node::SharedPtr& node,
  const std::string& peg_frame,
  double target_z,
  const std::string& label)
{
  const std::string arm_group = "arm";
  const std::string tool_frame = "tool0";


  mtc::Task task;

  task.stages()->setName(label);

  task.loadRobotModel(node);

  task.setProperty(
    "group",
    arm_group);

  task.setProperty(
    "ik_frame",
    tool_frame);


  // -------------------------------------------------------
  // Planners
  // -------------------------------------------------------

  auto pipeline_planner =
    std::make_shared<mtc::solvers::PipelinePlanner>(
      node);

  auto cartesian_planner =
    std::make_shared<mtc::solvers::CartesianPath>();

  cartesian_planner->setMaxVelocityScalingFactor(
    0.10);

  cartesian_planner->setMaxAccelerationScalingFactor(
    0.10);

  cartesian_planner->setStepSize(
    0.005);


  // -------------------------------------------------------
  // Current state
  // -------------------------------------------------------

  auto current_state =
    std::make_unique<mtc::stages::CurrentState>(
      "current state");

  auto* current_state_ptr =
    current_state.get();

  task.add(
    std::move(current_state));


  // -------------------------------------------------------
  // OMPL connection
  // -------------------------------------------------------

  auto connect =
    std::make_unique<mtc::stages::Connect>(
      "OMPL move to pre-target",
      mtc::stages::Connect::GroupPlannerVector{
        {arm_group, pipeline_planner}
      });

  connect->setTimeout(
    10.0);

  task.add(
    std::move(connect));


  // -------------------------------------------------------
  // Target container
  // -------------------------------------------------------

  auto target_container =
    std::make_unique<mtc::SerialContainer>(
      "target");

  task.properties().exposeTo(
    target_container->properties(),
    {"group"});

  target_container->properties().configureInitFrom(
    mtc::Stage::PARENT,
    {"group"});


  // -------------------------------------------------------
  // Final Cartesian approach
  //
  // 4 cm straight movement toward +X of the peg frame.
  //
  // The final pose is at x = -0.040 m.
  // Therefore the Cartesian segment begins approximately
  // at x = -0.080 m.
  // -------------------------------------------------------

  auto cartesian_approach =
    std::make_unique<mtc::stages::MoveRelative>(
      "cartesian approach",
      cartesian_planner);

  cartesian_approach->properties().configureInitFrom(
    mtc::Stage::PARENT,
    {"group"});

  cartesian_approach->setIKFrame(
    tool_frame);

  cartesian_approach->setMinMaxDistance(
    0.04,
    0.04);

  geometry_msgs::msg::Vector3Stamped
    approach_direction;

  approach_direction.header.frame_id =
    peg_frame;

  approach_direction.vector.x = 1.0;
  approach_direction.vector.y = 0.0;
  approach_direction.vector.z = 0.0;

  cartesian_approach->setDirection(
    approach_direction);

  target_container->insert(
    std::move(cartesian_approach));


  // -------------------------------------------------------
  // Generate side target with free orientation
  // -------------------------------------------------------

  auto generate_pose =
    std::make_unique<mtc::stages::GenerateRandomPose>(
      "generate side target orientations");

  geometry_msgs::msg::PoseStamped
    target_pose;

  target_pose.header.frame_id =
    peg_frame;

  target_pose.pose.position.x =
    -0.040;

  target_pose.pose.position.y =
    0.0;

  target_pose.pose.position.z =
    target_z;

  target_pose.pose.orientation.x =
    0.0;

  target_pose.pose.orientation.y =
    0.0;

  target_pose.pose.orientation.z =
    0.0;

  target_pose.pose.orientation.w =
    1.0;

  generate_pose->setPose(
    target_pose);


  generate_pose->sampleDimension<
    std::uniform_real_distribution>(
      mtc::stages::GenerateRandomPose::ROLL,
      2.0 * M_PI);

  generate_pose->sampleDimension<
    std::uniform_real_distribution>(
      mtc::stages::GenerateRandomPose::PITCH,
      2.0 * M_PI);

  generate_pose->sampleDimension<
    std::uniform_real_distribution>(
      mtc::stages::GenerateRandomPose::YAW,
      2.0 * M_PI);

  generate_pose->setMaxSolutions(
    300);

  generate_pose->setMonitoredStage(
    current_state_ptr);


  // -------------------------------------------------------
  // Collision-aware IK
  // -------------------------------------------------------

  auto compute_ik =
    std::make_unique<mtc::stages::ComputeIK>(
      "compute IK",
      std::move(generate_pose));

  compute_ik->setMaxIKSolutions(
    32);

  compute_ik->setMinSolutionDistance(
    0.1);

  compute_ik->setIKFrame(
    tool_frame);

  compute_ik->properties().configureInitFrom(
    mtc::Stage::PARENT,
    {"group"});

  compute_ik->properties().configureInitFrom(
    mtc::Stage::INTERFACE,
    {"target_pose"});

  target_container->insert(
    std::move(compute_ik));

  task.add(
    std::move(target_container));


  // -------------------------------------------------------
  // Initialize
  // -------------------------------------------------------

  try
  {
    task.init();
  }
  catch (const mtc::InitStageException& e)
  {
    RCLCPP_ERROR_STREAM(
      node->get_logger(),
      label << " initialization failed:\n"
            << e);

    return false;
  }


  // -------------------------------------------------------
  // Plan
  // -------------------------------------------------------

  RCLCPP_INFO(
    node->get_logger(),
    "Planning: %s",
    label.c_str());

  const auto result =
    task.plan(20);

  if (!result)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Planning FAILED: %s",
      label.c_str());

    return false;
  }


  RCLCPP_INFO(
    node->get_logger(),
    "Planning PASSED: %s | solutions: %zu",
    label.c_str(),
    task.solutions().size());


  // -------------------------------------------------------
  // Execute
  // -------------------------------------------------------

  task.introspection().publishSolution(
    *task.solutions().front());

  const auto execution_result =
    task.execute(
      *task.solutions().front());

  if (execution_result.val !=
      moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Execution FAILED: %s | code: %d",
      label.c_str(),
      execution_result.val);

    return false;
  }


  RCLCPP_INFO(
    node->get_logger(),
    "Execution PASSED: %s",
    label.c_str());

  return true;
}


// =========================================================
// Cartesian retreat
//
// Move 4 cm directly away from the peg after reaching
// the side target.
// =========================================================

bool retreatFromTarget(
  const rclcpp::Node::SharedPtr& node,
  const std::string& peg_frame,
  const std::string& label)
{
  const std::string arm_group = "arm";
  const std::string tool_frame = "tool0";


  mtc::Task task;

  task.stages()->setName(label);

  task.loadRobotModel(node);

  task.setProperty(
    "group",
    arm_group);


  auto cartesian_planner =
    std::make_shared<mtc::solvers::CartesianPath>();

  cartesian_planner->setMaxVelocityScalingFactor(
    0.10);

  cartesian_planner->setMaxAccelerationScalingFactor(
    0.10);

  cartesian_planner->setStepSize(
    0.005);


  auto current_state =
    std::make_unique<mtc::stages::CurrentState>(
      "current state");

  task.add(
    std::move(current_state));


  auto retreat =
    std::make_unique<mtc::stages::MoveRelative>(
      "cartesian retreat",
      cartesian_planner);

  retreat->setGroup(
    arm_group);

  retreat->setIKFrame(
    tool_frame);

  retreat->setMinMaxDistance(
    0.04,
    0.04);


  geometry_msgs::msg::Vector3Stamped
    retreat_direction;

  retreat_direction.header.frame_id =
    peg_frame;

  retreat_direction.vector.x =
    -1.0;

  retreat_direction.vector.y =
    0.0;

  retreat_direction.vector.z =
    0.0;

  retreat->setDirection(
    retreat_direction);

  task.add(
    std::move(retreat));


  try
  {
    task.init();
  }
  catch (const mtc::InitStageException& e)
  {
    RCLCPP_ERROR_STREAM(
      node->get_logger(),
      label << " initialization failed:\n"
            << e);

    return false;
  }


  RCLCPP_INFO(
    node->get_logger(),
    "Planning: %s",
    label.c_str());

  const auto result =
    task.plan(10);

  if (!result)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Planning FAILED: %s",
      label.c_str());

    return false;
  }


  task.introspection().publishSolution(
    *task.solutions().front());

  const auto execution_result =
    task.execute(
      *task.solutions().front());

  if (execution_result.val !=
      moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "Execution FAILED: %s | code: %d",
      label.c_str(),
      execution_result.val);

    return false;
  }


  RCLCPP_INFO(
    node->get_logger(),
    "Execution PASSED: %s",
    label.c_str());

  return true;
}


// =========================================================
// One theoretical Hanoi transfer
//
// No gripping yet.
//
// 1. Move to source ring
// 2. Cartesian retreat
// 3. Move to destination position
// 4. Cartesian retreat
// =========================================================

bool executeHanoiMove(
  const rclcpp::Node::SharedPtr& node,
  const HanoiMove& move,
  int move_number)
{
  RCLCPP_INFO(
    node->get_logger(),
    "========================================");

  RCLCPP_INFO(
    node->get_logger(),
    "HANOI MOVE %d: %s | %s -> %s",
    move_number,
    move.ring.c_str(),
    move.source_frame.c_str(),
    move.destination_frame.c_str());

  RCLCPP_INFO(
    node->get_logger(),
    "========================================");


  if (!approachTarget(
        node,
        move.source_frame,
        move.source_z,
        "approach source"))
  {
    return false;
  }


  if (!retreatFromTarget(
        node,
        move.source_frame,
        "retreat from source"))
  {
    return false;
  }


  if (!approachTarget(
        node,
        move.destination_frame,
        move.destination_z,
        "approach destination"))
  {
    return false;
  }


  if (!retreatFromTarget(
        node,
        move.destination_frame,
        "retreat from destination"))
  {
    return false;
  }


  return true;
}


// =========================================================
// MAIN
// =========================================================

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);


  rclcpp::NodeOptions options;

  options.automatically_declare_parameters_from_overrides(
    true);


  auto node =
    std::make_shared<rclcpp::Node>(
      "hanoi_full_dry_run",
      options);


  rclcpp::executors::MultiThreadedExecutor
    executor;

  executor.add_node(
    node);


  std::thread spin_thread(
    [&executor]()
    {
      executor.spin();
    });


  rclcpp::sleep_for(
    2s);


  // =======================================================
  // Full 3-ring Tower of Hanoi:
  //
  // A -> B
  //
  // Ring center heights are theoretical.
  // Rings are NOT attached/moved yet.
  // =======================================================

  const std::vector<HanoiMove> moves = {

    // 1. Small A -> B
    {
      "small",
      "peg_a_frame",
      "peg_b_frame",
      0.050,
      0.010
    },

    // 2. Medium A -> C
    {
      "medium",
      "peg_a_frame",
      "peg_c_frame",
      0.030,
      0.010
    },

    // 3. Small B -> C
    {
      "small",
      "peg_b_frame",
      "peg_c_frame",
      0.010,
      0.030
    },

    // 4. Large A -> B
    {
      "large",
      "peg_a_frame",
      "peg_b_frame",
      0.010,
      0.010
    },

    // 5. Small C -> A
    {
      "small",
      "peg_c_frame",
      "peg_a_frame",
      0.030,
      0.010
    },

    // 6. Medium C -> B
    {
      "medium",
      "peg_c_frame",
      "peg_b_frame",
      0.010,
      0.030
    },

    // 7. Small A -> B
    {
      "small",
      "peg_a_frame",
      "peg_b_frame",
      0.010,
      0.050
    }
  };


  for (std::size_t i = 0;
       i < moves.size();
       ++i)
  {
    if (!executeHanoiMove(
          node,
          moves[i],
          static_cast<int>(i + 1)))
    {
      RCLCPP_ERROR(
        node->get_logger(),
        "Full Hanoi dry-run FAILED at move %zu.",
        i + 1);

      executor.cancel();

      if (spin_thread.joinable())
      {
        spin_thread.join();
      }

      rclcpp::shutdown();

      return 1;
    }
  }


  RCLCPP_INFO(
    node->get_logger(),
    "========================================");

  RCLCPP_INFO(
    node->get_logger(),
    "FULL 7-MOVE HANOI DRY-RUN PASSED.");

  RCLCPP_INFO(
    node->get_logger(),
    "========================================");


  executor.cancel();

  if (spin_thread.joinable())
  {
    spin_thread.join();
  }


  rclcpp::shutdown();

  return 0;
}