#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_task_constructor_msgs/msg/solution.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/introspection.h>
#include <moveit/task_constructor/solvers/cartesian_path.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages/compute_ik.h>
#include <moveit/task_constructor/stages/connect.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <moveit/task_constructor/stages/fixed_state.h>
#include <moveit/task_constructor/stages/generate_pose.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/move_to.h>

namespace mtc = moveit::task_constructor;
using namespace std::chrono_literals;

// Verify the measured layout and initial ring positions before planning.
moveit_msgs::msg::PlanningScene check_scene(const rclcpp::Node::SharedPtr& node, bool dry_run,
                                           double table_z, bool board_removed)
{
  // Requires a check of the planning scene and waits for 10s to  recieve it.
  auto client = node->create_client<moveit_msgs::srv::GetPlanningScene>(
      "/get_planning_scene");
  if (!client->wait_for_service(10s))
    throw std::runtime_error("Start MoveGroup before planning");

  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  request->components.components = 0;
  auto future = client->async_send_request(request);
  if (future.wait_for(10s) != std::future_status::ready)
    throw std::runtime_error("No planning-scene response");
  const auto scene = future.get()->scene;
  const auto& objects = scene.world.collision_objects;
  if (board_removed) {
    bool platform_present = false;
    for (const auto& object : objects) {
      if (object.id == "robot_platform")
        platform_present = true;
      if (object.id == "hanoi_table" || object.id.compare(0, 4, "peg_") == 0 ||
          object.id.compare(0, 5, "ring_") == 0)
        throw std::runtime_error("Board-removed mode requires the Hanoi fixtures to be absent");
    }
    if (!platform_present)
      throw std::runtime_error("Missing scene object: robot_platform");
    return scene;
  }

  // Lamba function. Checks the cartesian positions of the puzzle components.
  auto check = [&](const std::string& name, double x, double y, double z) {
    for (const auto& object : objects) {
      if (object.id != name)
        continue;
      const auto& p = object.pose.position;
      if (object.header.frame_id != "world" ||
          std::abs(p.x - x) > 1e-4 || std::abs(p.y - y) > 1e-4 ||
          std::abs(p.z - z) > 1e-4)
        throw std::runtime_error("Unexpected initial position: " + name);
      return;
    }
    throw std::runtime_error("Missing scene object: " + name);
  };
  check("hanoi_table", 0.23, 0.0, table_z / 2);
  check("peg_left", 0.19, 0.10, table_z + 0.04);
  check("peg_middle", 0.19, 0.0, table_z + 0.04);
  check("peg_right", 0.19, -0.10, table_z + 0.04);
  if (dry_run) {
    for (const auto& object : objects) {
      if (object.id == "ring_small" || object.id == "ring_medium" || object.id == "ring_large")
        throw std::runtime_error("Load the empty-board collision scene for a dry run");
    }
  } else {
    check("ring_small", 0.19, 0.10, table_z + 0.05);
    check("ring_medium", 0.19, 0.10, table_z + 0.03);
    check("ring_large", 0.19, 0.10, table_z + 0.01);
  }
  return scene;
}

// A complete straight-line translation, preserving the starting orientation.
auto translation(const std::string& name,
                 const mtc::solvers::CartesianPathPtr& planner,
                 double dx, double dy, double dz, const std::string& tool)
{
  auto stage = std::make_unique<mtc::stages::MoveRelative>(name, planner);
  stage->setGroup("arm");
  stage->setIKFrame(tool);

  const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
  // Galactic MoveRelative uses a negative minimum to honor the solver's full-path result.
  stage->setMinMaxDistance(-1.0, distance);

  // Direction vector calculation (the direction that the straight-line will follow)
  geometry_msgs::msg::Vector3Stamped direction;
  direction.header.frame_id = "world";
  direction.vector.x = dx / distance;
  direction.vector.y = dy / distance;
  direction.vector.z = dz / distance;
  stage->setDirection(direction);
  return stage;
}

// Only the carried ring's intentional support contacts are permitted.
void support_contact(mtc::ContainerBase& container, const std::string& name,
                     const std::string& ring, const std::string& support, bool allow)
{
  // Turns off the collisions when one ring is on top of another to prevent moveit errors.
  auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(name);
  stage->allowCollisions(ring, support, allow);
  container.add(std::move(stage));
}

// Describes each ring, e.g. {"ring_small", 0.035}
struct Ring
{
  std::string name;
  double outer_radius;
};


struct Transfer
{
  // Unsigned integers that indicates the ring that is being transfered, the starting and final peg.
  // e.g {0, 0, 2}: Small ring from left peg to the right one.
  std::size_t ring;
  std::size_t from;
  std::size_t to;
};

bool build_task(mtc::Task& task, const rclcpp::Node::SharedPtr& node,
                bool approach_only, bool dry_run, const moveit_msgs::msg::PlanningScene& scene_msg,
                const std::string& start_angles, double peg_clearance,
                const std::string& initial_pose, bool thor_gripper, double table_z, bool home_only,
                double home_retreat, bool home_via, double clearance_z, bool first_transfer)
{
  task.setName(first_transfer ? "Hanoi: first transfer" : clearance_z != 0.0 ? "Hanoi: vertical clearance test" :
               home_only ? "Hanoi: return home" : approach_only ? "Hanoi: first ring approach" :
                               "Hanoi: all seven transfers (planning only)");
  task.loadRobotModel(node);
  task.setProperty("group", "arm");
  task.setTimeout(thor_gripper ? 55.0 : 300.0);

  // Planner initialization
  auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(node, "ompl");
  pipeline->setProperty("max_velocity_scaling_factor", approach_only ? 0.08 : 0.1);
  pipeline->setProperty("max_acceleration_scaling_factor", 0.1);

  // Cartesian path solver initialization
  auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();

  // Sets scaling of velocity
  cartesian->setMaxVelocityScaling(0.1);

  // Sets scaling of accelaration
  cartesian->setMaxAccelerationScaling(0.1);

  // Check Cartesian interpolation at 2 mm intervals.
  cartesian->setStepSize(0.002);
  cartesian->setMinFraction(1.0);

  // Array with the rings definition
  const std::array<Ring, 3> rings{{
      {"ring_small", 0.035}, {"ring_medium", 0.0425}, {"ring_large", 0.05}}};

  // Array with peg_names
  const std::array<std::string, 3> peg_names{{"left", "middle", "right"}};

  // Each peg's position in the y-axis
  const std::array<double, 3> peg_y{{0.10, 0.0, -0.10}};

  // Transfers needed to complete the puzzle
  const std::array<Transfer, 7> moves{{
      {0, 0, 2},  // small: left -> right
      {1, 0, 1},  // medium: left -> middle
      {0, 2, 1},  // small: right -> middle
      {2, 0, 2},  // large: left -> right
      {0, 1, 0},  // small: middle -> left
      {1, 1, 2},  // medium: middle -> right
      {0, 0, 2},  // small: left -> right
  }};

  // Bottom to top; ring indices increase with size.
  // One stack for each peg. In the start all rings in the left one.
  std::array<std::vector<std::size_t>, 3> stacks;
  stacks[0] = {2, 1, 0};

  const std::string tool = thor_gripper ? "gripper_tcp" : "end_effector_link";
  const std::vector<std::string> fingers{"gripper_finger_left", "gripper_finger_right"};
  auto jaw_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

  // Ring width
  constexpr double thickness = 0.02;

  // Vertical position over the ring before attempting approach and gripping
  const double approach_z = table_z + (thor_gripper ? 0.103 : 0.13);

  // The height in which the manipulator will perform the transfers
  // With the Thor gripper the bottom of a carried disk clears the peg by 5 mm.
  // Keep the lower portion of the rounded fingertips in the 20 mm-high ring wall.
  constexpr double thor_pad_height = 0.016;
  const double tool_height = thor_gripper ? thor_pad_height : 0.0;
  const double carrying_z = table_z + (thor_gripper ? 0.095 : 0.11) + tool_height;
  constexpr double pi = 3.141592653589793;

  // MoveItTaskConstructor initialization
  std::unique_ptr<mtc::Stage> current;
  bool include_initial_move = false;
  if (approach_only || dry_run || home_only || clearance_z != 0.0) {
    const auto& model = task.getRobotModel();
    auto scene = std::make_shared<planning_scene::PlanningScene>(model);
    scene->setPlanningSceneMsg(scene_msg);
    const auto* group = model->getJointModelGroup("arm");
    if (!group || group->getVariableCount() != 7)
      throw std::runtime_error("Expected seven arm joints");
    std::istringstream input(start_angles);
    std::vector<double> positions(7);
    for (double& position : positions) {
      if (!(input >> position) || !std::isfinite(position))
        throw std::runtime_error("Provide seven measured start angles in degrees");
      position *= pi / 180.0;
    }
    std::string extra;
    if (input >> extra)
      throw std::runtime_error("Expected exactly seven measured start angles");
    auto& state = scene->getCurrentStateNonConst();
    state.setJointGroupPositions(group, positions);
    if (thor_gripper) {
      const auto* jaws = model->getJointModelGroup("thor_gripper");
      if (!jaws || !state.setToDefaultValues(jaws, "let"))
        throw std::runtime_error("Unable to initialize the Thor jaws at the approach opening");
    }
    state.update();
    if (!state.satisfiesBounds(group) || scene->isStateColliding(state))
      throw std::runtime_error("Measured starting pose is outside bounds or in collision");
    if (!initial_pose.empty()) {
      auto target = state;
      if (!target.setToDefaultValues(group, initial_pose))
        throw std::runtime_error("Unknown named arm pose: " + initial_pose);
      target.update();
      if (!target.satisfiesBounds(group) || scene->isStateColliding(target))
        throw std::runtime_error("Named initial pose is outside bounds or in collision: " + initial_pose);
      include_initial_move = state.distance(target, group) > 1e-6;
    }
    current = std::make_unique<mtc::stages::FixedState>("measured SSH start", scene);
  } else {
    current = std::make_unique<mtc::stages::CurrentState>("current scene");
  }
  mtc::Stage* previous_end = current.get();
  task.add(std::move(current));
  if (clearance_z != 0.0) {
    auto vertical = translation("Move vertically for clearance inspection", cartesian, 0, 0, clearance_z, tool);
    vertical->restrictDirection(mtc::stages::MoveRelative::FORWARD);
    task.add(std::move(vertical));
    return false;
  }
  if (include_initial_move) {
    if (home_retreat > 0.0) {
      auto retreat = translation("Lift clear before returning home", cartesian, 0, 0, home_retreat, tool);
      retreat->restrictDirection(mtc::stages::MoveRelative::FORWARD);
      task.add(std::move(retreat));
    }
    if (home_via) {
      auto intermediate = std::make_unique<mtc::stages::MoveTo>("Move to thor_return_via", pipeline);
      intermediate->setGroup("arm");
      intermediate->setGoal("thor_return_via");
      task.add(std::move(intermediate));
    }
    auto initial = std::make_unique<mtc::stages::MoveTo>("Move to " + initial_pose, pipeline);
    initial->setGroup("arm");
    initial->setGoal(initial_pose);
    previous_end = initial.get();
    task.add(std::move(initial));
  }
  if (home_only)
    return include_initial_move;


  for (std::size_t number = 0; number < moves.size(); ++number) {

    // Moves are objects of the Transfer struct. Arguments move.ring, move.from, move.to.
    const auto& move = moves[number];

    // ring object of Rings struct
    const auto& ring = rings[move.ring];
    auto& source = stacks[move.from];
    auto& destination = stacks[move.to];

    // Check if the source peg is empty. Check if the ring of the current transfer is the ring at the top of the pegg
    // Check if destination peg already has a ring if yes checks the size of the ring (0-small, 1-medium, 2-large). If it's larger error (Basic law of the puzzle)
    if (source.empty() || source.back() != move.ring ||
        (!destination.empty() && move.ring > destination.back()))
      throw std::runtime_error("Illegal Hanoi transfer " + std::to_string(number + 1));

    // Taking into consideration the number of rings in source / destination peg since less rings lower grip point and vice versa.
    const double grip_z = table_z + (source.size() - 0.5) * thickness + tool_height;
    const double place_z = table_z + (destination.size() + 0.5) * thickness + tool_height;
    // The jaws close along world X across the near wall. Account for the
    // curvature of the hole across the approximately 16 mm wide fingertips.
    constexpr double ring_wall = 0.010;
    constexpr double pad_half_width = 0.008;
    const double inner_radius = ring.outer_radius - ring_wall;
    const double inner_pad_radius = std::sqrt(
        inner_radius * inner_radius - pad_half_width * pad_half_width);
    const double wall_at_pad = ring.outer_radius - inner_pad_radius;
    const double contact_x = 0.19 - ring.outer_radius +
                             (thor_gripper ? wall_at_pad / 2 - 0.0015 : -peg_clearance);
    const double grip_angle = -std::acos(wall_at_pad / 0.070);

    // Check if there is another ring under the one of this transfer if yes save it's name, if no "hanoi_table"
    const std::string source_support = source.size() > 1 ?
        rings[source[source.size() - 2]].name : "hanoi_table";

    // Check if there is a ring in the destination peg
    const std::string destination_support = destination.empty() ?
        "hanoi_table" : rings[destination.back()].name;

    // Print the transfer in the terminal
    const std::string label = std::to_string(number + 1) + ": " + ring.name +
        " " + peg_names[move.from] + " -> " + peg_names[move.to];
    RCLCPP_INFO(node->get_logger(), "%s; contact X=%.4f, grip Z=%.3f, place Z=%.3f m",
                label.c_str(), contact_x, grip_z, place_z);

    // Container initialization with the moves need to be done
    auto transfer = std::make_unique<mtc::SerialContainer>(label);

    // MTC Connect initialization, use the planner for the arm to connect the states.
    auto connect = std::make_unique<mtc::stages::Connect>(
        "move to source approach",
        mtc::stages::Connect::GroupPlannerVector{{"arm", pipeline}});
    connect->setTimeout(10.0);
    transfer->add(std::move(connect));

    // Descend move to approach a ring. Checks plans for a defined final state
    if (!approach_only) {
      auto descend = translation("descend to ring", cartesian,
                                 0, 0, grip_z - approach_z, tool);
      descend->restrictDirection(mtc::stages::MoveRelative::BACKWARD);
      transfer->add(std::move(descend));
    }

    //
    auto candidates = std::make_unique<mtc::Alternatives>("grip candidates");
    const bool fixed_thor_yaw = thor_gripper && approach_only;
    double approach_yaw = 0.0;
    if (fixed_thor_yaw)
      node->get_parameter("thor_approach_yaw", approach_yaw);
    if (!std::isfinite(approach_yaw))
      throw std::runtime_error("Invalid Thor approach yaw");
    const int candidate_count = fixed_thor_yaw ? 1 : (thor_gripper ? 2 : 8);
    for (int index = 0; index < candidate_count; ++index) {
      const double yaw = fixed_thor_yaw ? approach_yaw :
          (thor_gripper ? index * pi : index * pi / 4.0);
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "world";
      pose.pose.position.x = contact_x;
      pose.pose.position.y = peg_y[move.from];
      pose.pose.position.z = approach_only ? approach_z : grip_z;
      // Lean the wrist away from the peg so the shank of the inside
      // finger clears the peg above the contact point.
      const double pitch = thor_gripper ? -7.0 * pi / 180.0 : 0.0;
      const double cx = std::cos(yaw / 2.0);
      const double sy = std::sin(yaw / 2.0);
      pose.pose.orientation.x = std::cos(pitch / 2.0) * cx;
      pose.pose.orientation.y = std::cos(pitch / 2.0) * sy;
      pose.pose.orientation.z = -std::sin(pitch / 2.0) * cx;
      pose.pose.orientation.w = -std::sin(pitch / 2.0) * sy;

      auto generator = std::make_unique<mtc::stages::GeneratePose>(
          approach_only ? "approach pose" : "grip pose");
      generator->setPose(pose);

      // Later transfers must use the preceding transfer's planned scene.
      generator->setMonitoredStage(previous_end);

      // Initiallizes and computes Inverse Kinematics
      auto ik = std::make_unique<mtc::stages::ComputeIK>(
          "grip IK " + std::to_string(index), std::move(generator));
      ik->setGroup("arm");
      ik->setIKFrame(tool);
      ik->setMaxIKSolutions(thor_gripper ? 4 : 16);
      ik->setMinSolutionDistance(0.1);
      ik->setTimeout(5.0);
      ik->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
      candidates->add(std::move(ik));
    }
    transfer->add(std::move(candidates));
    if (approach_only) {
      task.add(std::move(transfer));
      return false;
    }

    if (!dry_run) {
      support_contact(*transfer, "allow source support contact",
                      ring.name, source_support, true);
      if (thor_gripper) {
        auto contact = std::make_unique<mtc::stages::ModifyPlanningScene>("allow finger contact");
        contact->allowCollisions(ring.name, fingers, true);
        transfer->add(std::move(contact));
        auto close = std::make_unique<mtc::stages::MoveTo>("grip", jaw_planner);
        close->setGroup("thor_gripper");
        close->setGoal(std::map<std::string, double>{{"gripperbase_to_armgearright", grip_angle}});
        transfer->add(std::move(close));
      }
      auto grip = std::make_unique<mtc::stages::ModifyPlanningScene>("attach ring");
      grip->attachObject(ring.name, tool);
      transfer->add(std::move(grip));
    }

    transfer->add(translation("lift clear of pegs", cartesian,
                              0, 0, carrying_z - grip_z, tool));
    if (!dry_run)
      support_contact(*transfer, "restore source support collision check",
                      ring.name, source_support, false);

    transfer->add(translation("carry to destination", cartesian,
                              0, peg_y[move.to] - peg_y[move.from], 0, tool));
    if (!dry_run)
      support_contact(*transfer, "allow destination support contact",
                      ring.name, destination_support, true);

    transfer->add(translation("lower onto destination stack", cartesian,
                              0, 0, place_z - carrying_z, tool));
    if (!dry_run) {
      auto release = std::make_unique<mtc::stages::ModifyPlanningScene>("detach ring");
      release->detachObject(ring.name, tool);
      transfer->add(std::move(release));
      if (thor_gripper) {
        auto open = std::make_unique<mtc::stages::MoveTo>("let", jaw_planner);
        open->setGroup("thor_gripper");
        open->setGoal("let");
        transfer->add(std::move(open));
      }
      support_contact(*transfer, "restore destination support collision check",
                      ring.name, destination_support, false);
    }

    auto retreat = translation("retreat above stack", cartesian,
                               0, 0, approach_z - place_z, tool);
    previous_end = retreat.get();
    transfer->add(std::move(retreat));
    if (thor_gripper) {
      auto contact = std::make_unique<mtc::stages::ModifyPlanningScene>("restore finger collision checks");
      contact->allowCollisions(ring.name, fingers, false);
      previous_end = contact.get();
      transfer->add(std::move(contact));
    }
    task.add(std::move(transfer));

    // This predicts the next planning stage; it does not change the live scene.
    source.pop_back();
    destination.push_back(move.ring);
    if (first_transfer)
      return false;
  }

  if (!stacks[0].empty() || !stacks[1].empty() ||
      stacks[2] != std::vector<std::size_t>{2, 1, 0})
    throw std::runtime_error("Hanoi sequence does not end with the right stack solved");
  return include_initial_move;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "small_ring_transfer",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  mtc::Task task;
  int result = 0;
  bool inspect_task = false;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr preview_publisher;
  try {
    bool approach_only = false;
    node->get_parameter("approach_only", approach_only);
    std::string start_angles;
    node->get_parameter("start_angles", start_angles);
    bool dry_run = false;
    node->get_parameter("dry_run", dry_run);
    if (dry_run && approach_only)
      throw std::runtime_error("Choose either the seven-transfer dry run or the first approach");
    bool thor_gripper = false;
    node->get_parameter("thor_gripper", thor_gripper);
    bool home_only = false;
    node->get_parameter("home_only", home_only);
    double test_descent = 0.0;
    node->get_parameter("test_descent", test_descent);
    double test_lift = 0.0;
    node->get_parameter("test_lift", test_lift);
    if (!std::isfinite(test_descent) || test_descent < 0.0 ||
        !std::isfinite(test_lift) || test_lift < 0.0 || (test_descent > 0.0 && test_lift > 0.0))
      throw std::runtime_error("Select at most one finite, nonnegative clearance distance");
    const double clearance_z = test_lift - test_descent;
    if (clearance_z != 0.0 && (!thor_gripper || home_only || approach_only || dry_run))
      throw std::runtime_error("Vertical clearance tests must be used by themselves with Thor");
    if (home_only && (approach_only || dry_run))
      throw std::runtime_error("Choose home only, first approach, or dry run");
    double home_retreat = 0.0;
    node->get_parameter("home_retreat", home_retreat);
    bool home_via = false;
    node->get_parameter("home_via", home_via);
    if (home_via && (!home_only || !thor_gripper || home_retreat > 0.0))
      throw std::runtime_error("Thor home waypoint requires home-only mode without a vertical retreat");
    if (!std::isfinite(home_retreat) || home_retreat < 0.0 || (!home_only && home_retreat > 0.0))
      throw std::runtime_error("Retreat distance must be finite and nonnegative, and requires home-only mode");
    double table_z = 0.10;
    node->get_parameter("table_top", table_z);
    if (!std::isfinite(table_z) || table_z <= 0.0)
      throw std::runtime_error("Invalid table top height");
    if (thor_gripper && dry_run)
      throw std::runtime_error("The Thor model requires the loaded-board scene");
    bool board_removed = false;
    node->get_parameter("board_removed", board_removed);
    if (board_removed && !home_only)
      throw std::runtime_error("Board-removed mode requires home-only planning");
    bool first_transfer = false;
    node->get_parameter("first_transfer", first_transfer);
    if (first_transfer && (!thor_gripper || approach_only || dry_run || home_only || clearance_z != 0.0))
      throw std::runtime_error("First transfer requires the loaded Thor scene and no other planning mode");
    const auto scene = check_scene(node, dry_run, table_z, board_removed);
    double peg_clearance = 0.0;
    if (dry_run)
      node->get_parameter("peg_clearance", peg_clearance);
    if (!std::isfinite(peg_clearance) || peg_clearance < 0.0)
      throw std::runtime_error("Empty-board peg clearance must be finite and nonnegative");
    std::string initial_pose;
    if (home_only)
      initial_pose = thor_gripper ? "thor_start" : "home";
    else if (dry_run)
      node->get_parameter("initial_pose", initial_pose);
    const bool include_initial_move =
        build_task(task, node, approach_only, dry_run, scene, start_angles, peg_clearance, initial_pose,
                   thor_gripper, table_z, home_only, home_retreat, home_via, clearance_z, first_transfer);
    if (home_only && !include_initial_move)
      throw std::runtime_error("Measured start is already at " + initial_pose);
    const bool solved = task.plan(1);
    inspect_task = true;
    if (!solved) {
      RCLCPP_ERROR(node->get_logger(), "No solution found. Inspect the failed stages.");
      result = 1;
    } else {
      task.introspection().publishSolution(*task.solutions().front());
      if (first_transfer || approach_only || home_only || dry_run || clearance_z != 0.0) {
        moveit_task_constructor_msgs::msg::Solution solution;
        const auto& best = *task.solutions().front();
        best.fillMessage(solution);
        best.start()->scene()->getPlanningSceneMsg(solution.start_scene);
        moveit_msgs::msg::DisplayTrajectory plan;
        plan.model_id = task.getRobotModel()->getName();
        plan.trajectory_start = solution.start_scene.robot_state;
        for (const auto& segment : solution.sub_trajectory) {
          if (!segment.trajectory.joint_trajectory.points.empty() ||
              !segment.trajectory.multi_dof_joint_trajectory.points.empty())
            plan.trajectory.push_back(segment.trajectory);
        }
        const bool two_part_return = home_retreat > 0.0 || home_via;
        if (first_transfer ? plan.trajectory.empty() :
            plan.trajectory.size() != (dry_run ? 42u + include_initial_move : 1u + two_part_return))
          throw std::runtime_error("Unexpected number of motion stages in preview");
        if (two_part_return) {
          auto& first = plan.trajectory.front().joint_trajectory;
          const auto& home = plan.trajectory.back().joint_trajectory;
          if (first.joint_names != home.joint_names || first.points.empty() || home.points.size() < 2)
            throw std::runtime_error("Incompatible return trajectories");
          const rclcpp::Duration offset(first.points.back().time_from_start);
          for (std::size_t i = 1; i < home.points.size(); ++i) {
            auto point = home.points[i];
            point.time_from_start = offset + rclcpp::Duration(point.time_from_start);
            first.points.push_back(std::move(point));
          }
          plan.trajectory.pop_back();
        }
        preview_publisher = node->create_publisher<moveit_msgs::msg::DisplayTrajectory>(
            first_transfer ? "/first_transfer/plan" : dry_run ? "/seven_transfer_dry_run/plan" : "/first_ring_approach/plan",
            rclcpp::QoS(1).transient_local());
        preview_publisher->publish(plan);
      }
      RCLCPP_INFO(node->get_logger(), "%s planned for preview.",
                  clearance_z > 0.0 ? "Clearance lift" : clearance_z < 0.0 ? "Clearance descent" :
                  first_transfer ? "First transfer" : home_only ? "Return home" : approach_only ? "First ring approach" : "All seven transfers");
    }
    RCLCPP_INFO(node->get_logger(), "Keep this node running for RViz inspection. Ctrl+C to exit.");
  } catch (const std::exception& error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    result = 1;
    inspect_task = false;
  }

  if (!inspect_task)
    executor.cancel();
  spinner.join();
  if (rclcpp::ok())
    rclcpp::shutdown();
  return result;
}
