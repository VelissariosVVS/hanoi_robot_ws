# myArm Hanoi on ROS 2 Galactic

The laptop runs MoveIt, RViz, and the Hanoi MoveIt Task Constructor planner in
an Ubuntu Focal container. The Pi needs only the robot description and mock
controller for the Wi-Fi experiment. The controller uses
`fake_components/GenericSystem`. The Hanoi MTC launch files plan and publish
solutions for inspection.

The local Galactic checks passed for the direct seven-joint trajectory, MoveIt
plan and execution, scene loading, and the MTC first-ring approach. The
complete seven-transfer plans still need planner investigation.

## Build and test on the laptop

Build the laptop image from this checkout using Docker Engine.

```bash
docker build -t hanoi-galactic:experiments .
```

Use the same Docker privileges used to build the previous Galactic image. The
new image includes the workspace overlay, Galactic MoveIt, and MTC built from
the pinned upstream Galactic revision. Docker fetches and builds MTC inside
the image. The Pi builds only the robot description and mock controller.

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

In another container terminal, source the overlay and start the full Hanoi
planning run. This launch loads the board scene. The MTC panel displays any
solution that the planner finds.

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

Give the container access to
the current X display and its authorization file when starting it.

```bash
docker run --rm -it --name hanoi-galactic --network host \
  -e DISPLAY -e QT_X11_NO_MITSHM=1 -e XAUTHORITY=/tmp/hanoi.xauth \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v "${XAUTHORITY:-$HOME/.Xauthority}:/tmp/hanoi.xauth:ro" \
  hanoi-galactic:experiments bash
```

Launch MoveIt with `rviz:=true` and use the **Motion Planning Tasks** panel
to inspect solutions while the MTC node is still running.
