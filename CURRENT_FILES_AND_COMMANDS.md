# Current myArm files and commands

The current hardware workflow uses SSH and SCP to capture a pose and transfer a MoveIt plan. The Pi executes the reviewed segments locally. Run the laptop commands from `~/myarm_ws` and source ROS in each laptop terminal that runs ROS commands.

```bash
cd ~/myarm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## Thor gripper and loaded-board RViz preview

See [Thor gripper assets and RViz commands](assets/thor-gripper/README.md) for
the flange-mounted gripper, platform-height scene, and seven-move solution with
animated gripping and release.

## Seven-transfer empty-board preview

This workflow plans all seven transfers from a measured joint pose with the three rings removed. MoveIt keeps the table, platform, and pegs in its collision scene. The planner follows the puzzle's nominal grasp and placement heights and omits virtual attachment and release. Use the RViz preview to review the solution before exporting a Pi package.

| File | What it does and why it is needed |
| --- | --- |
| `src/hanoi_moveit_config/launch/rsp.launch.py` | Starts the robot state publisher. Use it to provide the robot description and transforms for RViz. |
| `src/hanoi_moveit_config/launch/move_group.launch.py` | Starts MoveIt's planning services and collision scene. Set `allow_trajectory_execution:=false` for the preview. |
| `src/hanoi_moveit_config/scripts/hanoi_scene.py` | Loads the modeled fixtures and verifies that the scene contains them. Pass `--empty-board` after physically removing the rings to remove their world collision objects from MoveIt. |
| `src/hanoi_moveit_config/config/hanoi_world.sdf` | Supplies the fixture geometry and poses used by the scene loader. The physical peg and table positions must match this model. No separate command runs this file. |
| `src/hanoi_task_planning/launch/seven_transfer_dry_run.launch.py` | Starts the seven-transfer planner in wall-clock time with an explicit start pose. Pass the seven measured joint angles in degrees as `start_angles`. |
| `src/hanoi_task_planning/src/small_ring_transfer.cpp` | Implements the transfer order, nominal pose targets, and MoveIt Task Constructor stages. It checks the empty-board scene and start state, then publishes a solution for RViz. It is compiled into the executable started by the launch file. |
| `src/hanoi_moveit_config/launch/moveit_rviz.launch.py` | Opens the interface for selecting and inspecting the complete solution in the Motion Planning Tasks panel. |
| `src/hanoi_robot_interface/scripts/pi_ssh_feedback.py` | Reads the measured angles on the Pi for the explicit planning start pose. Use the SSH snapshot below with other serial readers stopped. |

After sourcing the workspace in each laptop terminal, start the robot state publisher and MoveIt in separate terminals:

```bash
ros2 launch hanoi_moveit_config rsp.launch.py
```

```bash
ros2 launch hanoi_moveit_config move_group.launch.py allow_trajectory_execution:=false
```

In the terminal where you captured `START_ANGLES` using the SSH snapshot below, load the scene and start planning:

```bash
ros2 run hanoi_moveit_config hanoi_scene.py --empty-board &&
  ros2 launch hanoi_task_planning seven_transfer_dry_run.launch.py start_angles:="$START_ANGLES"
```

Open RViz in another terminal:

```bash
QT_QPA_PLATFORM=xcb ros2 launch hanoi_moveit_config moveit_rviz.launch.py
```

Wait for `All seven transfers planned for preview.` Keep the planner running while you select the solution in RViz.

For an empty-board plan with more horizontal clearance, append
`peg_clearance:=0.015` to the seven-transfer launch command. This shifts the
nominal grasp and placement positions 15 mm away from the pegs. The value is
in metres and defaults to zero.

To visit the saved MoveIt pose before the seven transfers, also pass
`initial_pose:=Initial_state`. The planner starts from the measured
`start_angles`, plans a move to `Initial_state`, and includes that move in the
RViz preview and Pi package. Capture the arm's real pose even when it is
parked over a peg. The package builder checks this first move along with
the puzzle path. If the arm already starts at the named pose, the planner
can omit the initial move.

### Segmented seven-transfer preview

After rebuilding `hanoi_task_planning` and starting the seven-transfer planner
as above, run this in another sourced terminal. Choose a fresh output filename.

```bash
/usr/bin/python3 src/hanoi_robot_interface/scripts/preview_puzzle_segments.py \
  seven-transfer-segmented-preview.json
```

The script keeps the endpoints of all 42 puzzle stages and the optional
initial move, and selects intermediate
targets from the MTC solution. It asks MoveIt to check synchronized joint
interpolation between those targets in the empty-board scene. In RViz, set
**MotionPlanning → Planned Path → Trajectory Topic** to
`/segmented_puzzle_preview` and keep the script running. Use `--no-display`
to export the preview JSON and exit. To replay the saved preview with
the empty-board scene loaded and RViz listening on the topic above, run:

```bash
/usr/bin/python3 src/hanoi_robot_interface/scripts/preview_puzzle_segments.py \
  --replay seven-transfer-segmented-preview.json
```

### Full seven-transfer Pi package

Take a fresh joint snapshot and start the empty-board planner as above. The
tested empty-board profile uses `peg_clearance:=0.015`. After reviewing the
solution in RViz, leave the planner and its MoveGroup scene running. In a
sourced laptop terminal, use a new filename and package directory:

```bash
./src/hanoi_robot_interface/scripts/save_puzzle_plan.py puzzle-mtc.json
./src/hanoi_robot_interface/scripts/prepare_puzzle_package.py puzzle-mtc.json puzzle-run
```

The first command saves every original MTC point. The second keeps stage
endpoints, selects targets, and checks synchronized samples and the wider ±2°
joint ranges against the same MoveIt scene. Wait for the package and SHA-256
confirmation. Transfer the resulting directory manually:

```bash
scp -r puzzle-run er@192.168.0.3:~/
```

On the Pi, with the board clear and other arm serial readers stopped:

```bash
cd ~/puzzle-run
./validate_puzzle.py
```

This checks the package and reads the starting pose without sending a motion
command. Once it passes and the operator is beside the arm, run:

```bash
./execute_puzzle.py
```

The launcher revalidates the package and checks the live start of each stage.
It keeps one serial connection open for all seven transfers and stops at the
first failed stage. The joint threshold at each stage boundary is 1.5°, with
five stable readings required before advancing. Ctrl+C requests a stop. The
`puzzle-run-*.jsonl` log records each stage and its feedback. After a failure
or stop, take a fresh snapshot before preparing another run.

## First-ring approach planning and preview

| File | Purpose and command |
| --- | --- |
| `src/hanoi_moveit_config/launch/rsp.launch.py` | Robot description and transforms. Run `ros2 launch hanoi_moveit_config rsp.launch.py` in its own terminal. |
| `src/hanoi_moveit_config/launch/move_group.launch.py` | MoveIt planning services. Run `ros2 launch hanoi_moveit_config move_group.launch.py allow_trajectory_execution:=false` in its own terminal. |
| `src/hanoi_moveit_config/launch/moveit_rviz.launch.py` | RViz preview. Run `QT_QPA_PLATFORM=xcb ros2 launch hanoi_moveit_config moveit_rviz.launch.py` in its own terminal. |
| `src/hanoi_moveit_config/scripts/hanoi_scene.py` | Load the modeled Hanoi layout after MoveGroup starts. Run `ros2 run hanoi_moveit_config hanoi_scene.py`. Use the modeled initial ring layout only while it matches the physical setup. |
| `src/hanoi_task_planning/launch/first_ring_approach.launch.py` | First-ring approach preview in wall-clock time. Run `ros2 launch hanoi_task_planning first_ring_approach.launch.py start_angles:="$START_ANGLES"`, where `START_ANGLES` is a space-separated list of seven freshly measured angles in degrees. Stop any previous instance before exporting. |
| `src/hanoi_task_planning/src/small_ring_transfer.cpp` | MTC implementation used by the launch. After source changes, run `colcon build --packages-select hanoi_task_planning --symlink-install` from the sourced workspace. |
| `src/hanoi_robot_interface/scripts/export_planned_trajectory.py` | Export the current first-ring preview while its launch is still running. Run `/usr/bin/python3 src/hanoi_robot_interface/scripts/export_planned_trajectory.py --first-ring-approach "$HOME/first-ring-approach-$(date +%Y%m%d-%H%M%S).json"`. |
| `src/hanoi_robot_interface/scripts/validate_planned_trajectory.py` | The exporter imports its ROS plan receiver. No separate command is needed for the SSH workflow. |
| `src/hanoi_robot_interface/scripts/laptop_feedback_node.py` | Optional live display. Run `/usr/bin/python3 src/hanoi_robot_interface/scripts/laptop_feedback_node.py --ros-args -p ssh_host:=er@192.168.0.3`. This stream stalled on lab Wi-Fi. The snapshot workflow can plan without it. |

## Pi feedback, validation, and first-ring execution

| Workspace file | Pi command or use |
| --- | --- |
| `src/hanoi_robot_interface/scripts/pi_ssh_feedback.py` | Read-only SDK reader deployed as `~/pi_ssh_feedback.py`. At the Pi terminal run `printf 'read\nread\nread\n' \| python3 ~/pi_ssh_feedback.py`. From the laptop, run the SSH snapshot block below. |
| `src/hanoi_robot_interface/scripts/validate_offline_trajectory.py` | Deployed as `~/validate_offline_trajectory.py`. From the Pi run `python3 ~/validate_offline_trajectory.py "$plan" "$limits" --check-measured-start`. |
| `src/hanoi_robot_interface/scripts/run_offline_hardware.py` | Pi runner deployed as `~/run_offline_hardware.py`. Run `python3 ~/run_offline_hardware.py --help` to confirm `--approach-segments` is installed. |
| `src/hanoi_robot_interface/scripts/trajectory_execution.py` | Imported by the runner. Deploy with the runner. |
| `src/hanoi_robot_interface/scripts/trajectory_validation.py` | Imported by the validator and runner. Contains joint order, project limits, and start tolerance. |

Read one pose over SSH from the laptop with other Pi serial readers stopped:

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
) && printf 'Measured start (degrees): %s\n' "$START_ANGLES"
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

## Current artifacts

| File | Role |
| --- | --- |
| `first-ring-from-waypoint-18.json` | Full 123-point MTC plan from the measured pose after waypoint 18. Used to select the checked segments. |
| `first-ring-checked-segments.json` | 15 points including the start, used for the physical run. Review digest `87ae583c897ba1441e413b1e63675e4196912a79962239a8e963cb2ec86a4b7f`. Keep as evidence for the completed approach attempt. |
| `~/first-ring-segments-*.jsonl` on the Pi | Dispatch, feedback, and result logs. Run `log=$(ls -t "$HOME"/first-ring-segments-*.jsonl \| head -n 1)` then `tail -n 8 "$log"`. |
| `SESSION_HISTORY.md` | Records commissioning evidence and the last reported pose. |
