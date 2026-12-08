# myArm workflow and file map

The laptop runs ROS 2, MoveIt Task Constructor (MTC), collision checks, and RViz. The Pi reads and commands the arm over serial with `pymycobot`. SSH returns measured angles to the laptop. SCP transfers checked plans to the Pi.

| Workflow | Recorded result |
| --- | --- |
| Thor loaded-board preview | All seven transfers completed in RViz with virtual grip and release. |
| Physical empty-board dry run | The operator confirmed all seven transfers with the rings removed. The full export and Pi package are saved. |
| Physical Thor gripper | The user confirmed 1550 µs for small-ring grip and 1600 µs for release. The calibrated approach and partial lift were physically observed. The final waypoint checks timed out, and a complete physical loaded transfer remains pending. |

## Next-session handoff

The user will decide next session whether to continue with the Logitech
C270 camera. Camera work is pending that decision. The latest measured
robot pose is near `thor_start`, with Joint 2 about 1.23° above the
return target. The two-segment return via `thor_return_via` passed the
MoveIt checks and has no reported physical run. Read the arm again before
using any motion plan. The calibration, last physical results, and camera
setup discussed are in the [December 1 session history](SESSION_HISTORY.md#2026-12-01--thor-mount-calibration-and-physical-approach-tests).

## Current files, inputs, and outputs

This map covers the active workflows, their direct dependencies, and the earlier project files discussed in the inventory. Paths in the first column are relative to the workspace. The output of a configuration file is the information its consumer loads. A launch file starts processes, a ROS node publishes messages or calls services, and an imported Python helper returns data to the script that called it.

### Robot, scene, and planner

| File | Input | What it does and produces |
| --- | --- | --- |
| [myarm_300_pi.urdf](src/hanoi_robot_description/urdf/myarm_300_pi.urdf) | Arm [DAE and STL meshes](src/hanoi_robot_description/meshes/myarm_300_pi) for the base and joints 1–7. | Defines the seven-joint model, frames, visual geometry, and collision geometry. DAE provides visuals and metre-scale STL provides collision geometry. |
| [MoveIt arm URDF wrapper](src/hanoi_moveit_config/config/myarm_300_pi.urdf.xacro) | Base URDF, [ros2_control Xacro](src/hanoi_moveit_config/config/myarm_300_pi.ros2_control.xacro), and [initial_positions.yaml](src/hanoi_moveit_config/config/initial_positions.yaml). | Expands to the base robot description with the mock control system definition. Starting a controller requires a separate launch. The initial positions YAML supplies the named joint values used at startup. |
| [Thor URDF Xacro](src/hanoi_robot_description/urdf/myarm_300_pi.thor.urdf.xacro) | Base URDF, [Thor runtime DAE meshes](src/hanoi_robot_description/meshes/thor_gripper), and mounting yaw in radians. | Expands to a robot description with the articulated jaws and tool center point. |
| [Base SRDF](src/hanoi_moveit_config/config/myarm_300_pi.srdf) and [Thor SRDF Xacro](src/hanoi_moveit_config/config/myarm_300_pi.thor.srdf.xacro) | Link and joint names from the corresponding model. | Supply MoveIt planning groups, named states, and allowed collision pairs. The Thor variant also supplies the gripper group and jaw states. |
| [kinematics.yaml](src/hanoi_moveit_config/config/kinematics.yaml), [joint_limits.yaml](src/hanoi_moveit_config/config/joint_limits.yaml), and [pilz_cartesian_limits.yaml](src/hanoi_moveit_config/config/pilz_cartesian_limits.yaml) | Configured solver options and motion limits. | Supply the IK settings, joint planning bounds, and Pilz Cartesian limits respectively. |
| [hanoi_world.sdf](src/hanoi_moveit_config/config/hanoi_world.sdf) and [ring STLs](src/hanoi_moveit_config/config/meshes) | Measured or modeled object poses and dimensions. | Provide the table, platform, board, pegs, and ring geometry. The SDF also serves as the Gazebo world. |
| [hanoi_scene.py](src/hanoi_moveit_config/scripts/hanoi_scene.py) | Hanoi world and mesh references, MoveIt services, and the empty-board setting supplied by the dry-run launch. | Builds and applies collision objects to MoveIt and checks the result. Empty-board mode removes ring objects and retains the fixtures. |
| [small_ring_transfer.cpp](src/hanoi_task_planning/src/small_ring_transfer.cpp) | Robot configuration, planning scene, mode, start state, and the selected launch parameters. | Compiles to `small_ring_transfer`. It builds MTC stages and publishes the solution. Approach mode also publishes a trajectory on `/first_ring_approach/plan`. Dry-run mode publishes on `/seven_transfer_dry_run/plan`. |

### Laptop entry points and plan processing

| File | Input | What it does and produces |
| --- | --- | --- |
| [rsp.launch.py](src/hanoi_moveit_config/launch/rsp.launch.py) | Base MoveIt model and incoming joint states at runtime. | Starts `robot_state_publisher`, which publishes the robot description and transforms. |
| [move_group.launch.py](src/hanoi_moveit_config/launch/move_group.launch.py) | Base MoveIt configuration and launch arguments. | Starts `move_group`, which provides scene, planning, and collision-checking services. Use `allow_trajectory_execution:=false` for these laptop workflows. |
| [moveit_rviz.launch.py](src/hanoi_moveit_config/launch/moveit_rviz.launch.py) and [moveit.rviz](src/hanoi_moveit_config/config/moveit.rviz) | Robot configuration and saved display settings, plus ROS data from the running nodes. | Open RViz for reviewing the robot, scene, and task solution. |
| [thor_hanoi_preview.launch.py](src/hanoi_task_planning/launch/thor_hanoi_preview.launch.py) | Thor model and SRDF, initial positions, scene height, mount yaw, and playback options. Approach mode also accepts measured angles and grasp yaw. | Starts MoveIt, joint and robot state publishers, the scene loader, playback, and optional RViz. Starts the compiled planner after the scene loader exits successfully when planning is enabled. |
| [thor_rviz_playback.py](src/hanoi_task_planning/scripts/thor_rviz_playback.py) and [thor_hanoi_preview.rviz](src/hanoi_task_planning/config/thor_hanoi_preview.rviz) | Playback receives the MTC solution, initial joint states, the planning scene, and playback rate. The RViz profile selects the preview displays. | Playback publishes animated joint states and ring markers. The robot state publisher uses the animated states for transforms, and RViz displays the arm, jaws, and rings. |
| [seven_transfer_dry_run.launch.py](src/hanoi_task_planning/launch/seven_transfer_dry_run.launch.py) | Seven start angles in degrees, optional named initial pose, and peg clearance in metres. | Loads the empty-board scene and starts the compiled planner in dry-run mode after the scene is ready. |
| [first_ring_approach.launch.py](src/hanoi_task_planning/launch/first_ring_approach.launch.py) | Seven start angles in degrees, base-arm configuration, and the loaded planning scene. | Starts the compiled planner in base-arm approach mode. For the Thor model, use approach mode in the Thor launch. |
| [save_puzzle_plan.py](src/hanoi_robot_interface/scripts/save_puzzle_plan.py) | `/seven_transfer_dry_run/plan`, MoveIt scene information, and an output path. | Saves the full MTC export with stage trajectories and scene fingerprint. |
| [export_planned_trajectory.py](src/hanoi_robot_interface/scripts/export_planned_trajectory.py) | `/first_ring_approach/plan` in approach mode and an output path. | Saves the full first-ring approach trajectory as JSON. |
| [prepare_puzzle_package.py](src/hanoi_robot_interface/scripts/prepare_puzzle_package.py) | Full MTC JSON, a new package directory, and the matching running MoveIt scene. | Keeps stage endpoints, selects targets, and checks sampled states via `/check_state_validity`. Writes `puzzle.json`, `puzzle.sha256`, and copies the six Pi scripts listed below. |
| [prepare_approach_segments.py](src/hanoi_robot_interface/scripts/prepare_approach_segments.py) | In the CLI, full approach JSON, output path, selected point indices, and the matching MoveIt scene. As an import, segment endpoint joint angles. | The CLI writes checked approach JSON and prints its hash. The shared `segment_samples` function yields joint poses for collision checks. |
| [preview_puzzle_segments.py](src/hanoi_robot_interface/scripts/preview_puzzle_segments.py) | Joint trajectory points for its waypoint helper, or an MTC plan or saved preview when run as a CLI. | Returns selected point indices to the package builder. Its CLI can also check/export selected targets and display them in RViz. |
| [validate_planned_trajectory.py](src/hanoi_robot_interface/scripts/validate_planned_trajectory.py) | ROS topic and message type supplied by a caller. | Its `PlanReceiver` subscribes and exposes the received plan to the exporters and preview tool. |
| [puzzle_moveit.py](src/hanoi_robot_interface/scripts/puzzle_moveit.py) | ROS node, MoveIt service names and requests, or the active planning scene. | Returns service responses or the scene fingerprint used to check that the export and package were prepared against the same scene. |

### Pi entry points and shared helpers

| File | Input | What it does and produces |
| --- | --- | --- |
| [pi_ssh_feedback.py](src/hanoi_robot_interface/scripts/pi_ssh_feedback.py) | A `read` line on stdin and an available arm serial connection. | Reads the real arm and returns JSON with seven joint angles to the laptop over SSH. This reader is deployed separately in the Pi home directory. |
| [validate_puzzle.py](src/hanoi_robot_interface/scripts/validate_puzzle.py) | Package files and current joint readings via `puzzle_pi.py`. | Reports whether the package and measured start pass validation. |
| [execute_puzzle.py](src/hanoi_robot_interface/scripts/execute_puzzle.py) | Checked package, SDK limits, and measured arm feedback. | Executes the staged sequence through the shared runner and writes a `puzzle-run-*.jsonl` execution log. |
| [puzzle_pi.py](src/hanoi_robot_interface/scripts/puzzle_pi.py) | Package directory, local SDK limits, and serial device. | Returns validated package data, a managed arm connection, and results of the measured-start check. |
| [puzzle_plan.py](src/hanoi_robot_interface/scripts/puzzle_plan.py) | Stage data or package JSON and checksum. | Provides stage ordering and package parsing/validation. The laptop tools also use it when writing plan data. |
| [trajectory_validation.py](src/hanoi_robot_interface/scripts/trajectory_validation.py) | Joint values, configured limits, trajectory data, or measured start values. | Supplies shared joint names and tolerances and checks order, numbers, limits, and start agreement. Used on both machines. |
| [trajectory_execution.py](src/hanoi_robot_interface/scripts/trajectory_execution.py) | Connected arm, targets, execution settings, and measured feedback. | Sends joint targets, checks settling, and returns the execution outcome. Shared by the full puzzle and approach runners. |
| [validate_offline_trajectory.py](src/hanoi_robot_interface/scripts/validate_offline_trajectory.py) | Approach JSON, SDK limit file, and optional measured-start check. | Reports the result of validating a standalone trajectory. |
| [run_offline_hardware.py](src/hanoi_robot_interface/scripts/run_offline_hardware.py) | Approach JSON, SDK limit file, requested log path, and execution options including the reviewed SHA-256 for segmented execution. | Checks the requested execution, runs the arm trajectory locally on the Pi, and records the outcome and feedback. |

The full package contains `validate_puzzle.py`, `execute_puzzle.py`, `puzzle_pi.py`, `puzzle_plan.py`, `trajectory_validation.py`, and `trajectory_execution.py`. The input data are `puzzle.json` and `puzzle.sha256`.

## Startup and call chains

### A. Thor preview on the laptop

`ros2 launch` → `thor_hanoi_preview.launch.py` → MoveIt and `hanoi_scene.py` → compiled `small_ring_transfer` → MTC solution topic → `thor_rviz_playback.py` → joint states and markers → robot transforms and RViz.

### B. Seven-transfer physical dry run

1. Laptop launches the model and MoveIt. The SSH command calls `pi_ssh_feedback.py` on the Pi. Its JSON is parsed into `START_ANGLES` on the laptop.
2. The laptop runs `seven_transfer_dry_run.launch.py`, which loads the empty-board scene and starts the planner with those angles. RViz receives the task solution for review.
3. `save_puzzle_plan.py` uses `PlanReceiver` to receive the trajectory and writes the full MTC JSON. `prepare_puzzle_package.py` reads that JSON, imports the waypoint and sampling helpers, calls MoveIt for sampled-state checks, and writes the package.
4. SCP copies the package to the Pi. `validate_puzzle.py` uses `puzzle_pi.py` to read it and check the starting pose. `execute_puzzle.py` uses the same package loader and calls `trajectory_execution.py`, which talks to the arm over serial.

### C. First-ring approach

The base-arm launch or Thor launch starts the same compiled planner in approach mode. The approach export topic feeds `export_planned_trajectory.py`. The output JSON feeds `prepare_approach_segments.py`, which checks the chosen segments against the matching MoveIt scene. The checked JSON is copied to the Pi for the standalone validator and runner. This path moves the arm to an approach pose. The full physical grip, lift, transfer, and release sequence remains a separate milestone.

## Test A — Thor gripper in RViz

On the laptop, open a terminal and run these commands in order.

```bash
cd ~/myarm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=222 ros2 launch hanoi_task_planning thor_hanoi_preview.launch.py playback_rate:=1.0
```

Wait for the animation to start. Check that the jaws grip and release on each transfer, the carried ring follows the gripper, and all three rings finish stacked on the right peg. Press Ctrl+C to end the preview.

## Test B — Real arm, empty board

Remove all three rings, confirm the physical fixtures match the empty-board model, and stop other processes that use the arm's serial port. Keep the arm at the measured start while preparing the plan. Stay beside the robot for the motion step.

### 1. Source ROS on the laptop

Run this in **each laptop terminal** used below. All laptop ROS processes for this test need the same ROS domain.

```bash
cd ~/myarm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

### 2. Start the model and MoveIt on the laptop

In laptop terminal 1, start the robot state publisher and leave it running.

```bash
ros2 launch hanoi_moveit_config rsp.launch.py
```

In laptop terminal 2, start MoveIt in planning mode and leave it running.

```bash
ros2 launch hanoi_moveit_config move_group.launch.py allow_trajectory_execution:=false
```

### 3. Capture the measured pose, load the scene, and plan

In laptop terminal 3, deploy the reader if it is missing on the Pi or its source changed.

```bash
scp src/hanoi_robot_interface/scripts/pi_ssh_feedback.py er@192.168.0.3:~/
```

Run the following in the same terminal. It starts planning only after the snapshot contains seven finite joint angles and the empty-board scene loads successfully. The launch arguments reproduce the profile used for the completed empty-board dry run.

```bash
START_ANGLES=$(
  set -o pipefail
  ssh er@192.168.0.3 'printf "read\n" | python3 ~/pi_ssh_feedback.py' |
    python3 -c 'import json, math, sys
if sys.stdin.readline().strip() != "ready":
    sys.exit("Pi feedback reader did not report ready")
angles = json.loads(sys.stdin.readline())["angles_deg"]
if len(angles) != 7 or not all(type(a) in (int, float) and math.isfinite(a) for a in angles):
    sys.exit("Expected seven finite angles")
print(*angles)'
) &&
printf 'Measured start (degrees): %s\n' "$START_ANGLES" &&
ros2 launch hanoi_task_planning seven_transfer_dry_run.launch.py \
  start_angles:="$START_ANGLES" peg_clearance:=0.015 initial_pose:=Initial_state
```

Wait for `All seven transfers planned for preview.` Leave the planner and MoveIt running through the export and package checks.

### 4. Review the plan in RViz

In laptop terminal 4, open RViz.

```bash
QT_QPA_PLATFORM=xcb ros2 launch hanoi_moveit_config moveit_rviz.launch.py
```

In **Motion Planning Tasks**, select the solution and review the move to the initial pose and the seven transfers. Check the clearances around the fixtures. For a laptop-only test of the empty-board plan, stop here.

### 5. Export, check, and copy the package

In laptop terminal 5, run the following. The full MTC export stays on the laptop. Only the checked package is copied to the Pi.

```bash
run_dir="puzzle-run-$(date +%Y%m%d-%H%M%S)"
python3 src/hanoi_robot_interface/scripts/save_puzzle_plan.py "${run_dir}-mtc.json" &&
python3 src/hanoi_robot_interface/scripts/prepare_puzzle_package.py "${run_dir}-mtc.json" "$run_dir" &&
scp -r "$run_dir" er@192.168.0.3:~/ &&
printf 'Pi package directory: ~/%s\n' "$run_dir"
```

The builder prints a SHA-256 checksum after all sampled states pass. Record the directory printed at the end.

### 6. Validate on the Pi before moving

In the Pi terminal, replace the example directory name with the one printed in step 5.

```bash
cd ~/puzzle-run-YYYYMMDD-HHMMSS && python3 validate_puzzle.py
```

Proceed only if validation passes. If the arm has moved or the starting pose check fails, measure it again and prepare a fresh plan.

### 7. Execute on the Pi and check the result

**This command moves the real arm.** Run it from the validated package directory with the board empty and the operator beside the robot.

```bash
python3 execute_puzzle.py
```

A complete run prints `All seven empty-board transfers completed.` The script prints the path to its JSONL log. If a stage fails, the runner stops the sequence. Ctrl+C requests a stop. After an interrupted run, capture a fresh pose before preparing another run.

## Test C — First-ring approach planning and standalone Pi runner

On the laptop, use the same sourced workspace and SSH snapshot as in Test B. For the **base-arm approach**, start the base model and MoveIt as in Test B, load the matching scene with `ros2 run hanoi_moveit_config hanoi_scene.py`, and then run:

```bash
ros2 launch hanoi_task_planning first_ring_approach.launch.py start_angles:="$START_ANGLES"
```

For the **Thor approach**, use the Thor launch in its own ROS domain so its model and scene are used by the exporter and checker. Set the mount yaw, approach yaw, and table height to match the setup when they differ from the launch defaults. The Thor launch loads the scene itself.

```bash
export ROS_DOMAIN_ID=222
ros2 launch hanoi_task_planning thor_hanoi_preview.launch.py \
  approach_only:=true start_angles:="$START_ANGLES" robot_platform_height:=0.077
```

With the modeled tabletop at 0.100 m, a 0.077 m platform puts the
tabletop 23 mm above the robot mounting surface. The approach models the
Thor jaws in the release position. Verify the physical jaw opening before
using an approach checked in that configuration.

The calibrated Thor mount rotation is +46.66° (0.814370628981 rad).
The Thor starting pose is `thor_start`, with joint angles
`[-2.02, 12.21, 9.40, -42.36, -4.21, -114.87, -46.66]` in degrees.
The stationary Thor RViz view (`plan:=false`) opens at this pose.

Before each standalone physical test or transfer, confirm the arm is at
`thor_start` with a fresh Pi joint reading. If it is elsewhere, plan a
checked return to `thor_start` using the same launch with
`home_only:=true` in place of `approach_only:=true` and supply a fresh
`start_angles` reading. When starting above a peg, `home_retreat` sets
the initial vertical lift in metres. Use the same export, segment check,
and measured-start validation below for the return path. Take another
joint reading on arrival and use those measured angles for the next plan.
For a return via `thor_return_via`, use `home_via:=true` and retain the
named intermediate pose when selecting the checked segment endpoints.

To run that return from the laptop with live Pi feedback:

```bash
cd ~/myarm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 src/hanoi_robot_interface/scripts/return_to_thor_start.py --execute
```

Omit `--execute` to prepare a checked plan without moving the arm.
`--lift 0.008` adds an 8 mm vertical retreat before the return when
needed. Stand beside the robot for execution. The script prompts for SSH
authentication when needed, reads the Pi, uses the calibrated Thor scene,
and runs the existing Pi validator before the existing motion runner.

For a standalone vertical clearance move, use either `test_lift` or
`test_descent` in metres in place of `approach_only`, with fresh
`start_angles` from the stopped arm. Use the same export and segment
checker before considering motion.

If the entire Hanoi table, pegs, and rings have been physically moved
clear, launch the home move with `board_removed:=true`. This keeps the
robot platform in the collision scene and applies only to home planning.

Keep the corresponding planner and MoveIt running. In another sourced laptop terminal in the same ROS domain, export the approach:

```bash
full_plan="$PWD/first-ring-approach-$(date +%Y%m%d-%H%M%S).json"
python3 src/hanoi_robot_interface/scripts/export_planned_trajectory.py \
  --first-ring-approach "$full_plan"
```

Deploy the scripts from the laptop when they change:

```bash
scp -o ConnectTimeout=5 src/hanoi_robot_interface/scripts/{pi_ssh_feedback,validate_offline_trajectory,run_offline_hardware,trajectory_execution,trajectory_validation}.py er@192.168.0.3:/home/er/
```

Prepare a new first-ring segment export on the laptop after loading the matching
Hanoi scene and exporting the new approach. From the preview, choose increasing
source point indices including 0 and the final point. Set `full_plan` to the
new export, `local_plan` to a new output path, and `waypoints` to a Bash array
of the selected indices.

```bash
/usr/bin/python3 src/hanoi_robot_interface/scripts/prepare_approach_segments.py \
  "$full_plan" "$local_plan" "${waypoints[@]}"
```

Each segment must stay within 5° between adjacent joint targets. The preparer
asks MoveIt to check 41 synchronized poses and a three-level grid over the seven
joint ranges, including the runner's ±2° margin. Keep the matching scene loaded
and fixed throughout the check. These are sampled poses. Select closer waypoints
and rerun if MoveIt rejects a segment. The preparer writes the export and prints
its SHA-256 after all checks pass.

For a new reviewed plan, set `local_plan` to its laptop path and copy it to the Pi:

```bash
sha256sum "$local_plan"
scp -o ConnectTimeout=5 "$local_plan" er@192.168.0.3:/home/er/
```

On the Pi, locate its installed SDK limits:

```bash
limits=$(python3 -c 'import pymycobot; from pathlib import Path; print(Path(pymycobot.__file__).with_name("robot_limit.json"))')
```

For a **new, reviewed segment export**, set `plan` to the Pi path, run the read-only start check, and use the reviewed SHA-256. At the local Pi terminal, with a clear path, other serial readers stopped, and the operator supervising:

```bash
python3 ~/run_offline_hardware.py "$plan" "$limits" \
  "$HOME/first-ring-segments-$(date +%Y%m%d-%H%M%S).jsonl" \
  --plan-sha256 "$reviewed_sha256" --sdk-speed 1 --approach-segments --execute
```

That command moves the arm. Use the checked segment export prepared above. The current initial approach file starts from a pose the arm has already left.

## Build files and generated directories

| File or directory | Input and result |
| --- | --- |
| [Description CMakeLists.txt](src/hanoi_robot_description/CMakeLists.txt) | Takes the description package source and installs the URDFs, meshes, and display launch so ROS can locate them. |
| [MoveIt CMakeLists.txt](src/hanoi_moveit_config/CMakeLists.txt) | Takes the MoveIt package source and installs its configuration, launches, and scene script. |
| [Task planning CMakeLists.txt](src/hanoi_task_planning/CMakeLists.txt) | Takes the planner source and ROS dependencies, builds the executable, and installs the preview launch, playback script, and RViz configuration. |
| Package manifests | Each `package.xml` declares package metadata and dependencies for ROS build and discovery. |
| `build/`, `install/`, and `log/` | Colcon consumes the ROS package sources. These directories hold build intermediates, the runnable workspace and its setup script, and build logs respectively. |

## Earlier work and saved outputs

| File or group | Input and result |
| --- | --- |
| [display.launch.py](src/hanoi_robot_description/launch/display.launch.py) | Takes the arm URDF and joint state input. Starts the standalone visualization used to inspect the robot geometry. |
| [myarm_20240318.stp](myarm_20240318.stp) and [reference images](assets/Images) | CAD and visual reference material for modeling and inspection. The converted runtime mesh files live in the description package. |
| [setup_assistant.launch.py](src/hanoi_moveit_config/launch/setup_assistant.launch.py) | Opens the MoveIt Setup Assistant. A model and operator selections are used to generate planning groups, collision exclusions, and configuration files. |
| [mock_control.launch.py](src/hanoi_moveit_config/launch/mock_control.launch.py), [ros2_controllers.yaml](src/hanoi_moveit_config/config/ros2_controllers.yaml), and [moveit_controllers.yaml](src/hanoi_moveit_config/config/moveit_controllers.yaml) | The mock launch takes the control wrapper and controller settings and provides a software trajectory controller. The YAML files define the ROS 2 controller and how MoveIt addresses it. |
| [gazebo.launch.py](src/hanoi_moveit_config/launch/gazebo.launch.py), [Gazebo URDF wrapper](src/hanoi_moveit_config/config/myarm_300_pi.gazebo.urdf.xacro), and [gazebo_moveit.launch.py](src/hanoi_moveit_config/launch/gazebo_moveit.launch.py) | Gazebo consumes the world and simulation robot description and provides simulated state and controllers. The MoveIt wrapper starts MoveIt and RViz with simulation time. |
| [generate_hanoi_assets.py](src/hanoi_moveit_config/tools/generate_hanoi_assets.py) | Takes geometry dimensions defined in code and generates ring STL assets. The runtime scene uses the saved meshes. |
| [small_ring_transfer.launch.py](src/hanoi_task_planning/launch/small_ring_transfer.launch.py) | Takes MoveIt configuration and starts the shared C++ planner for the earlier task-planning workflow. |
| [Early interface scripts](src/hanoi_robot_interface/scripts) | `pi_feedback_server.py` exposed Pi serial readings over HTTP. `laptop_feedback_node.py` took remote readings and published ROS joint states. `hardware_trajectory_bridge.py` accepted ROS trajectory goals and delegated hardware work to `robot_worker.py`. `execute_offline_trajectory.py` is an earlier standalone trajectory entry point. |
| [Thor CAD and control references](assets/thor-gripper) | Upstream STL, STEP, FreeCAD, and control examples used as modeling references. The Thor preview reads the runtime DAEs from the description package. |
| [November 19 export](puzzle-20261119-161731-mtc.json) and [Pi package](puzzle-20261119-161731) | Saved full MTC output and matching checked package from the completed empty-board dry run. |
| [Checked Thor approach](first-ring-thor-checked-approach.json), [rotated approach](first-ring-thor-rotated-approach.json), and [horizontal adjustment](first-ring-thor-horizontal-adjustment.json) | Saved standalone segment trajectories for specific poses. Each has its own expected start and targets. |

[Session history](SESSION_HISTORY.md) records the milestones and earlier experiments. [Current files and commands](CURRENT_FILES_AND_COMMANDS.md) retains the detailed first-ring and preview notes.
