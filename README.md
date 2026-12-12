# myArm Hanoi on ROS 2 Galactic

The laptop runs MoveIt, RViz, and the Hanoi MoveIt Task Constructor planner in
an Ubuntu Focal container. The Pi needs only the robot description and mock
controller for the Wi-Fi experiment. The controller uses
`fake_components/GenericSystem`. The Hanoi MTC launch files plan and publish
solutions for inspection.

The mock mirrors commanded positions into joint states. It does not simulate
loads, contact, or motor dynamics. The local MoveIt launch controls the seven arm joints and
one powered Thor joint. Five mimic joints follow the powered joint.
Use `thor:=false` for the original arm-only model. The Pi mock and
`local_mock:=false` default to arm-only operation.
The complete seven-transfer plans still need planner investigation.

## Watch all seven transfers in MuJoCo

Use a **laptop terminal** in the repository root. The workspace already has
a local Python environment on the development laptop. On a new checkout,
create it once with Python 3.12.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r simulation/requirements.txt
```

Open the interactive viewer with the following command. Close the window
to exit after the final placement.

```bash
.venv/bin/python simulation/hanoi.py --view
```

Run the contact checks without a window or record a 3× speed MP4.

```bash
.venv/bin/python simulation/hanoi.py
mkdir -p log
MUJOCO_GL=egl .venv/bin/python simulation/hanoi.py --video log/hanoi-seven.mp4
```

The [MuJoCo experiment](simulation/hanoi.py) uses the myArm STL files,
the Galactic Thor DAE meshes, its one driven hinge and five coupled
hinges, the 112 mm TCP and the 72 mm platform. The model follows
[MuJoCo Menagerie’s Panda example](https://github.com/google-deepmind/mujoco_menagerie/blob/main/franka_emika_panda/panda.xml)
for implicit integration, joint coupling and separate contact geometry.
The Thor assets retain their [original license](src/hanoi_robot_description/meshes/thor_gripper/LICENSE).

The standalone solver samples 24 rim angles per transfer. It uses a 10°
inclination and ranks reachable candidates by joint travel on one analytical
IK branch. The fingers grip each free ring through contact. The run checks
two-sided contact throughout the horizontal carry, lift clearance and all
three ring positions after every release. It fails if a ring is more than
5 mm from its expected center.

This simulation runs independently of ROS and does not replay MTC output.
MuJoCo uses convex finger contacts, segmented ring collisions, estimated
masses, high-friction fingertips, gravity compensation and idealized servo
gains. Robot self-contact is excluded. The short sleeve at the wrist is a
visual representation of the fixed mount. Treat this as a test of the
modeled geometry and contact assumptions. Real grip forces and friction
still need measurement.

## Build and test on the laptop

Build the laptop image from this checkout using Docker Engine.

```bash
docker build -t hanoi-galactic:develop4 .
```

Use the same Docker privileges used to build the previous Galactic image. The
new image includes the workspace overlay, Galactic MoveIt, and MTC built from
the pinned upstream Galactic revision. Docker fetches and builds MTC inside
the image. The Pi builds only the robot description and mock controller.

Run the headless check in a fresh container with only loopback networking.
This keeps mock trajectory commands isolated from the lab network.

```bash
docker run --rm --network none hanoi-galactic:develop4 tests/check_mock.sh
```

The check loads the puzzle and requires both trajectory controllers and
the joint state broadcaster to be active. It sends a two-second arm
trajectory, uses MoveIt to return to zero and move to `home`, then moves
the jaw to `wide` and back to `let`. It checks the commanded positions
on `/joint_states` within 0.001 rad. A failure exits nonzero and
prints the launch log. This check covers the local mock only. It does not
test the Pi, a hardware driver, RViz, or the seven-transfer planner.

Start the container with the [Linux desktop command below](#rviz-on-the-linux-desktop).
Inside the container, bring up the local mock and MoveIt.

```bash
cd /opt/hanoi_ws
source install/setup.bash
export ROS_DOMAIN_ID=43
ros2 launch hanoi_moveit_config move_group.launch.py rviz:=true
```

Before loading the board, use the standard MoveIt **MotionPlanning** display
in RViz to select the `arm` group, set the goal to the named `home` pose,
and choose **Plan & Execute**. Use **Plan** alone to preview. Run the tests on
the mock controller in this launch.

Switch **Planning Group** to `thor_gripper`. Set **Start State** to
**current**, select `wide` and choose **Plan & Execute**. Repeat with
`let` to restore the initial gap. The `hand_controller` accepts
`FollowJointTrajectory` goals on `/hand_controller/follow_joint_trajectory`
for `gripperbase_to_armgearright`. The arm keeps its seven-joint action
at `/arm_controller/follow_joint_trajectory`. Moving the fingers alone
does not attach a ring to the robot.

To distinguish a preview from execution, turn off **MotionPlanning → Planned
Path → Loop Animation** and watch the scene robot. Choose `zero` to return.
In another host terminal, enter the same container to inspect feedback and
load the board without starting the task planner.

```bash
docker exec -it hanoi-galactic bash
source /opt/hanoi_ws/install/setup.bash
export ROS_DOMAIN_ID=43
ros2 control list_controllers
ros2 topic echo --qos-reliability best_effort /joint_states
# Stop echo with Ctrl+C, then load the scene.
ros2 run hanoi_moveit_config hanoi_scene.py
```

The original arm-only MTC experiments require the matching model.
For these, restart the MoveIt launch with `thor:=false` before running
the following command in the second shell.
The MTC panel displays any solution that the planner finds.

```bash
source install/setup.bash
export ROS_DOMAIN_ID=43
ros2 launch hanoi_task_planning small_ring_transfer.launch.py
```

## Use the Pi mock controller over lab Wi-Fi

Copy the current description package and setup scripts to the Pi. Check the
Pi's current Wi-Fi address before syncing from this checkout.

```bash
ssh er@"$PI_IP" 'mkdir -p ~/hanoi_galactic_ws/src ~/hanoi_galactic_ws/scripts'
rsync -a src/hanoi_robot_description er@"$PI_IP":hanoi_galactic_ws/src/
rsync -a scripts/{build_galactic.sh,lab_dds.bash} er@"$PI_IP":hanoi_galactic_ws/scripts/
```

On the Pi, use the installed Galactic `ros2_control`, controllers, `xacro`,
`colcon`, and Cyclone DDS. Stop the old one-joint mock if it is still running.
Set `PI_IP` and `LAPTOP_IP` to the hosts' current Wi-Fi addresses, then run the following commands on the Pi.

```bash
cd ~/hanoi_galactic_ws
scripts/build_galactic.sh controller
source install/setup.bash
source scripts/lab_dds.bash "$PI_IP" "$LAPTOP_IP"
ros2 launch hanoi_robot_description myarm_mock_control.launch.py
```

On the laptop, stop the local mock/MoveIt launch and use the container with
`--network host`. In each container shell set the same two addresses and source
the overlay and DDS settings. Check the Pi action and joint states before starting MoveIt.

```bash
cd /opt/hanoi_ws
source install/setup.bash
source scripts/lab_dds.bash "$LAPTOP_IP" "$PI_IP"
ros2 action info /arm_controller/follow_joint_trajectory
ros2 topic echo --qos-reliability best_effort /joint_states
# Confirm all seven joints, then exit echo with Ctrl+C.
ros2 launch hanoi_moveit_config move_group.launch.py local_mock:=false rviz:=true
```

Run the same MoveIt and MTC checks as for the local mock. The DDS
settings use domain 42, Cyclone DDS, and both Wi-Fi addresses as unicast peers.

## Additional planning experiments

- `ros2 launch hanoi_task_planning small_ring_transfer.launch.py` loads the
  populated board and attempts the complete seven-transfer plan.
- `ros2 launch hanoi_task_planning first_ring_approach.launch.py start_angles:="..."`
  plans the first approach from seven space-separated angles in degrees. Load
  the board first with `ros2 run hanoi_moveit_config hanoi_scene.py`.
- `ros2 launch hanoi_task_planning seven_transfer_dry_run.launch.py start_angles:="..."`
  loads the empty board and plans the seven transfers. Use seven
  space-separated angles in degrees.
- `ros2 launch hanoi_task_planning thor_hanoi_preview.launch.py rviz:=false`
  starts standalone Thor planning. Use `rviz:=true` for standard MTC visualization. Stop the other MoveIt launch
  first so there is only one planning scene service in the domain.

## RViz on the Linux desktop

For local mock testing, use the desktop X socket and leave the network
isolated. For the separate Pi experiment, replace `--network none` with
`--network host` and omit `-e ROS_LOCALHOST_ONLY=1`.

```bash
docker run --rm -it --name hanoi-galactic --network none \
  --hostname "$(hostname)" -e ROS_LOCALHOST_ONLY=1 \
  -e DISPLAY -e QT_X11_NO_MITSHM=1 -e XAUTHORITY=/tmp/hanoi.xauth \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v "${XAUTHORITY:-$HOME/.Xauthority}:/tmp/hanoi.xauth:ro" \
  hanoi-galactic:develop4 bash
```

Launch MoveIt with `rviz:=true` and use the **Motion Planning Tasks** panel
to inspect solutions while the MTC node is still running.
