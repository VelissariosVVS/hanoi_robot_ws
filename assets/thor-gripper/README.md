# Thor gripper source assets

The six printed parts in `stl/`, `step/` and `freecad-src/` are from
[AngelLM/Thor at 286b081](https://github.com/AngelLM/Thor/tree/286b081fe6f056d87c379b884781ef77ff6a0159).
The runtime DAE meshes and articulated model geometry are from
[AngelLM/Thor-ROS at e11a56b](https://github.com/AngelLM/Thor-ROS/tree/e11a56b5aa0d89f0b68a3ea7bd084eab4a050952).
Both projects use the included CC BY-SA 4.0 license. The vendor meshes are
unmodified. The adapted xacro mounts the Thor gripper to the myArm flange,
retains the vendor linkage geometry and adds a Hanoi tool center point.

## RViz

Source ROS Jazzy and the workspace overlay. The first command opens the
platform-height scene with arm and gripper sliders. The second plans the loaded
seven-transfer puzzle. Run them in separate sessions.

```bash
ROS_DOMAIN_ID=222 ros2 launch hanoi_task_planning thor_hanoi_preview.launch.py plan:=false
ROS_DOMAIN_ID=222 ros2 launch hanoi_task_planning thor_hanoi_preview.launch.py
```

The animation starts automatically when the seven-move solution is ready and
loops after a brief pause on the solved stack. Use `playback_rate:=1.0` to
slow it down. The optional
`table_top` launch argument sets the playing surface height in metres and
shifts the pegs and the disks with it. The default 0.017 m aligns the
playing surface with the top of the myArm mounting platform.

MoveIt Task Constructor replans from the current simulated joint state at
launch. The RViz player follows its arm and jaw trajectories and displays the
disk attachment and release events from the solution. The jaws close across
the near wall of each disk, with one finger inside the hole and one outside.
The preview uses the CAD fingertip collision meshes, a 7° wrist tilt and a
13 mm approach and release gap to clear the peg.

## Future gripper interface

`control-reference/` contains the upstream ROS controller and its command
mapping. Thor-ROS uses `M3 S...` for its Thor PCB or `M280 P0 S...`
for its alternate controller. These are firmware-specific examples.
The simulated `grip` stage closes to a disk-dependent joint angle and
`let` returns to the 13 mm approach gap. Hardware integration requires the installed servo
and controller model, its connection, and measured open and grip settings.
The RViz launch starts a synthetic joint-state publisher and a planning-only
MoveGroup instance.
