# Active workflow for the myArm, Thor gripper and Hanoi puzzle

This guide uses ROS 2 Galactic inside Docker on the laptop. It works offline
once the image is present. No Pi, physical robot, camera or lab network is
required.

**Already in the RViz session with the gripper?** You reached `thor_start`
for the arm and `wide` for the hand. To try the full puzzle preview while
keeping that window open, go to [step 4](#4-plan-the-seven-transfers).
The preview opens a second RViz window with its own starting state.

| Session | What you can do | Where to look |
|---|---|---|
| Mock control, domain 43 | Plan and execute individual arm and jaw motions | RViz **MotionPlanning** and `/joint_states` |
| Puzzle preview, domain 44 | Ask MoveIt Task Constructor (MTC) for a complete seven-transfer solution | RViz **Motion Planning Tasks** and the planner terminal |

The individual motions have worked locally. A complete seven-transfer
solution has yet to be verified. The current puzzle launch disables
trajectory execution. A successful preview does not move the mock
controllers or solve the puzzle in the first window.

## 1. Start the Galactic container

The current Thor container is named `hanoi-thor`. Check from a **host terminal**.

```bash
docker ps --format 'table {{.Names}}\t{{.Image}}\t{{.Status}}'
```

If `hanoi-thor` is running with RViz, skip to step 3 or 4. The older
`hanoi-local` window has the arm only.

For a fresh start, use the local image that opened the working Thor window.
If the image is missing, build it from the Thor-enabled workspace first.

```bash
cd ~/galactic_ws
docker image inspect hanoi-galactic:thor-preview >/dev/null 2>&1 || \
  docker build -t hanoi-galactic:thor-preview .
```

In **host terminal A**, use the following command only when the container
name is free. It opens a shell inside a new container. The X11 socket and
authorization file let RViz draw on the Linux desktop. Networking is limited
to the container's own loopback interface.

```bash
docker run --rm -it --name hanoi-thor --network none \
  --hostname "$(hostname)" \
  -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=43 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e DISPLAY -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e XAUTHORITY=/tmp/hanoi.xauth \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v "${XAUTHORITY:-$HOME/.Xauthority}:/tmp/hanoi.xauth:ro" \
  hanoi-galactic:thor-preview bash
```

## 2. Open RViz with the arm, Thor and the puzzle

In **terminal A inside Docker**, load the installed workspace and start MoveIt.

```bash
cd /opt/hanoi_ws
source install/setup.bash
echo "$ROS_DISTRO"  # galactic
ros2 launch hanoi_moveit_config move_group.launch.py local_mock:=true thor:=true rviz:=true
```

Leave this terminal running. Wait for the arm and fingers to appear.
In **host terminal B**, enter the same container and load the scene.

```bash
docker exec -it hanoi-thor bash
cd /opt/hanoi_ws
source install/setup.bash
ros2 control list_controllers
ros2 run hanoi_moveit_config hanoi_scene.py
```

Expect `arm_controller`, `hand_controller` and `joint_state_broadcaster` to be
active. Look for **Hanoi scene ready: 9 objects loaded.** The nine objects
are the supporting surface, robot platform, table, three pegs and three
rings stacked on the left peg. The scene loader reads the
[world description](src/hanoi_moveit_config/config/hanoi_world.sdf),
applies the objects to MoveIt and reads them back for verification.
RViz displays that scene through `/monitored_planning_scene` in frame `world`.

## 3. Understand one planned and executed movement

In RViz, open **MotionPlanning → Planning**. Set **Start State** to
**current** before each move.

1. Choose planning group `arm` and goal `thor_start` or `home`.
2. Click **Plan** to see a preview. Click **Execute** to follow the saved
   path, or use **Plan & Execute** for both operations.
3. Switch to `thor_gripper`. Try `wide`, then `let` to restore the initial
   gap. Moving the jaws alone does not attach a ring.

To see the difference between playback and execution, disable **MotionPlanning
→ Planned Path → Loop Animation** in Displays. In terminal B, watch the
reported positions while executing, then press Ctrl+C to stop the echo.

```bash
ros2 topic echo --qos-reliability best_effort /joint_states
```

**How the trajectory is produced.** The named goal supplies joint angles.
MoveIt reads the current joint positions and collision scene. Its OMPL
planner searches for a valid path, and time parameterization assigns times
using the joint limits. The resulting trajectory contains joint names and
ordered points with positions in radians and a `time_from_start`. RViz
can animate the plan through `/display_planned_path` before execution.

**What execution does.** MoveIt sends a `FollowJointTrajectory` action goal
to the controller for the selected group.

| Group | Action | Commanded joints |
|---|---|---|
| `arm` | `/arm_controller/follow_joint_trajectory` | Seven arm joints |
| `thor_gripper` | `/hand_controller/follow_joint_trajectory` | `gripperbase_to_armgearright` |

The controllers interpolate the timed points in the 50 Hz control loop.
Galactic's mock hardware mirrors commanded positions into joint states.
The broadcaster publishes `/joint_states`, and the robot state publisher
uses the model to update link transforms, including the five mimic joints.
RViz shows the resulting pose. Contact forces and grasp success are not
simulated.

## 4. Plan the seven transfers

Open a **new host terminal C**. The domain override keeps the standalone
planner and its own MoveIt instance separate from the running mock.
Keep using this terminal for the preview.

```bash
docker exec -it -e ROS_DOMAIN_ID=44 hanoi-thor bash
cd /opt/hanoi_ws
source install/setup.bash
ros2 launch hanoi_task_planning thor_hanoi_preview.launch.py rviz:=true plan:=true
```

The [Thor preview launch](src/hanoi_task_planning/launch/thor_hanoi_preview.launch.py)
starts RViz, MoveIt and a joint state publisher, loads the populated board,
and starts the planner when scene loading succeeds. It initializes the arm
at **thor_start** and the jaws at **let**. It does not import the first
window's `wide` setting. No separate scene command is needed here.

### How the planner calculates the solution

The [task code](src/hanoi_task_planning/src/small_ring_transfer.cpp) already
specifies the logical solution for three rings. The planning problem is to
find feasible robot movements for all seven transfers in order.

| Move | Ring | From | To |
|---|---|---|---|
| 1 | Small | Left | Right |
| 2 | Medium | Left | Middle |
| 3 | Small | Right | Middle |
| 4 | Large | Left | Right |
| 5 | Small | Middle | Left |
| 6 | Medium | Middle | Right |
| 7 | Small | Left | Right |

For each transfer, MTC builds a sequence of stages.

1. Check the stack order. Calculate pickup and placement heights from the
   stack sizes, and the jaw angle from the ring geometry.
2. Generate candidate poses for the gripper tool frame `gripper_tcp`.
   Inverse kinematics finds arm joint values that reach those poses.
   OMPL connects the previous state to the approach.
3. Descend, allow the intended finger contact, close the jaws and attach the
   ring to the tool in the predicted planning scene.
4. Lift above the pegs, carry the ring across and lower it onto its support.
   The Cartesian planner checks these straight segments at 2 mm steps.
5. Detach the ring, return the jaws to `let`, retreat and restore collision
   checks. The resulting scene supplies the next transfer's starting state.

The task requests one complete solution with `task.plan(1)`. The Thor task
has a 55-second planning timeout. Printed transfer names show that the
stages were constructed. Wait for the actual planning result.

## 5. View the puzzle trajectory in RViz

**Publication is automatic on success.** The planner calls
`task.introspection().publishSolution(...)`. The result contains motion
segments and scene changes such as attaching and releasing rings. There
is no manual trajectory file to send to RViz.

1. Look for **All seven transfers planned for preview.** Leave terminal C
   running so RViz can inspect the task.
2. In the **second** RViz window, open **Motion Planning Tasks**. If hidden,
   enable it from **Panels** and check that the corresponding display is
   enabled in **Displays**.
3. Select **Hanoi: all seven transfers (planning only)** and select the
   successful solution for the top-level task. Inspect individual stages
   to see where the hand grips, carries and releases each ring.
4. Check the final preview state for all three rings on the right peg,
   largest at the bottom. The first window remains independent.

If the terminal says **No solution found**, inspect the failed stages in
the task panel. There is no complete trajectory to play. The full Thor
task uses MTC's solution display. The separate `/seven_transfer_dry_run/plan`
topic belongs to the empty-board experiment.

### Optional diagnostic for the first approach

Stop the preview with Ctrl+C in terminal C. In that same domain-44 shell,
try only the approach to the small ring from the named `thor_start` angles.
This argument takes seven angles in **degrees**, in joint order.

```bash
ros2 launch hanoi_task_planning thor_hanoi_preview.launch.py \
  rviz:=true plan:=true approach_only:=true \
  start_angles:="-2.02 12.21 9.40 -42.36 -4.21 -114.87 -46.66"
```

On success this publishes the MTC solution and a `DisplayTrajectory` on
`/first_ring_approach/plan`. It checks reaching the approach pose only.
It does not test picking up a ring or finishing the puzzle.

## End a session

Ctrl+C in terminal C stops the preview. The domain-43 mock can keep running.
For the interactive startup above, stop the launch in terminal A with Ctrl+C
and type `exit` to close the disposable container. For the existing detached
session, use `docker stop hanoi-thor` from the host when finished.

## Replay the first MTC approach in MuJoCo

In a **laptop terminal** in the workspace root, export one approach using
the installed Galactic preview image. The script starts an isolated
container, waits for `/first_ring_approach/plan` and exits. An optional
image tag argument selects a different local build.

```bash
bash scripts/export_approach.sh
```

After **Saved log/approach.json**, replay the file on the **laptop**.
Omit `--view` for a headless check. If export failed, a previous file may
still exist.

```bash
.venv/bin/python simulation/hanoi.py --approach log/approach.json --view
```

The file contains the arm `JointTrajectory` used in a
`FollowJointTrajectory` goal. MuJoCo starts at the first waypoint with
Thor at `let`, interpolates the supplied positions and derivatives at
2 ms physics steps and holds the last sample at the final step. It
reports tracking errors and flags detected robot contacts. The commanded
and achieved TCP use the same MuJoCo model. This checks tracking only.
No action server runs during replay. Real execution is reserved for the
ROS 2 arm and hand controller actions described in step 3.

## Replay the first complete MTC transfer in MuJoCo

Use a **laptop terminal** in the workspace root. To generate a fresh plan,
run the following command. This replaces the previous export on success.
The script builds the local task package inside a disposable offline
Galactic container, using the existing thor-preview image by default.

```bash
bash scripts/export_transfer.sh
```

After **Saved log/transfer.json**, use the following command on the
**laptop**. Omit `--view` for the headless checks.

```bash
.venv/bin/python simulation/hanoi.py --transfer log/transfer.json --view
```

The `first_transfer:=true` preview publishes the ordered arm and hand
motions on `/first_transfer/plan`. Replay keeps physics running between
stages and holds the inactive controller's last target. Each stage ends
on the next 2 ms physics step. A gap above 0.1 mrad between consecutive
targets for the same controller stops replay. The hand must hold the
small ring with both fingers through transport. During final lowering,
the table can take the load. Check the reported ring center errors
against the 5 mm tolerance. The expected result is the small ring on the
right peg and both other rings still on the left. No ROS 2 controller
or hardware runs during replay.
