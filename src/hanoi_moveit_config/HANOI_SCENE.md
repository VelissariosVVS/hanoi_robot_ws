# Measured Hanoi scene

World +X points from the robot toward the table. +Y is left when viewed from the
robot toward the table. Z=0 is the shared supporting surface. All file dimensions
are in metres. The robot base bottom is at Z=0.017 in the shared description URDF;
this elevation therefore also appears in standalone mock/RViz launches.

## Geometry

| Object | Size (boxes: X depth × Y width × Z height) | Centre (X, Y, Z) |
|---|---|---|
| Robot platform | 0.195 x 0.195 x 0.017 | (0, 0, 0.0085) |
| Solid Hanoi table | 0.20 x 0.30 x 0.10 | (0.23, 0, 0.05) |
| Left peg | diameter 0.013, height 0.08 | (0.19, +0.10, 0.14) |
| Middle peg | diameter 0.013, height 0.08 | (0.19, 0, 0.14) |
| Right peg | diameter 0.013, height 0.08 | (0.19, -0.10, 0.14) |
| Large ring | OD 0.10, ID 0.08, thickness 0.02 | (0.19, +0.10, 0.11) |
| Medium ring | OD 0.085, ID 0.065, thickness 0.02 | (0.19, +0.10, 0.13) |
| Small ring | OD 0.07, ID 0.05, thickness 0.02 | (0.19, +0.10, 0.15) |

The table's nearest edge is X=0.13; the peg row is 0.06 farther away.
The platform ends at X=0.0975, leaving a 0.0325 m horizontal gap to the table.
Peg tops are Z=0.18 and the top of the initial ring stack is Z=0.16.
The supporting surface is illustrated as a 2 x 2 x 0.05 box with its top at Z=0;
its extent and thickness are modeling assumptions, not supplied measurements.
Colors are illustrative. All nine environment objects are static, including rings.
This scene does not yet implement disk transfer, attachment or logical Hanoi state.

## Files and connections

- `tools/generate_hanoi_assets.py` records measured dimensions and generates
  `config/hanoi_world.sdf` and the three binary STL files in `config/meshes/`.
  Rings are closed annular meshes with 96 circumferential segments (768 triangles
  each). No solid cylinder is substituted for a ring's collision geometry.
- `launch/gazebo.launch.py` loads that world, the Gazebo control wrapper and the
  existing controllers. Resource paths include both ROS packages' share parents.
- `scripts/hanoi_scene.py` reads the same SDF geometry and mesh files and applies
  nine collision objects and their colors through MoveIt's `/apply_planning_scene`.
  It waits for MoveIt's services, checks their replies, checks object presence,
  then exits. Exit status zero after the ready message is normal.
- `launch/gazebo_moveit.launch.py` starts MoveGroup, RViz and that scene loader.
  All retain simulated time. Only this combined launch automatically adds the scene.
- The scene loader preserves the existing allowed-collision matrix and adds only
  the symmetric `base`/`robot_platform` mounting-contact allowance. The installed
  MoveIt/FCL checker detects that touching mount as a collision without the rule.
  Other robot/environment collision checks remain enabled.

Regenerate after intentionally changing the measured geometry:

```bash
python3 src/hanoi_moveit_config/tools/generate_hanoi_assets.py \
  --output-directory src/hanoi_moveit_config/config
colcon build --packages-select hanoi_robot_description hanoi_moveit_config
```

The loader intentionally supports the translation-only poses, boxes, cylinders and
binary STL package URIs used here. It rejects unsupported poses and geometry.
It does not synchronize arbitrary Gazebo edits or move objects during execution.

## Launch and visual validation

Stop the previous Gazebo/MoveIt session using Ctrl+C in its own launch terminals.
Do not run the mock backend or joint-state GUI alongside this workflow.
Source these in each new terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/myarm_ws/install/setup.bash
```

Terminal 1:

```bash
ros2 launch hanoi_moveit_config gazebo.launch.py
```

Wait for the robot to spawn and both controllers to become active. Terminal 2:

```bash
QT_QPA_PLATFORM=xcb ros2 launch hanoi_moveit_config gazebo_moveit.launch.py
```

Expected: a support platform beneath the robot, solid table, three pegs, and three
rings stacked on the left peg. MoveIt's scene loader should print:
`Hanoi scene ready: 9 fixed objects; rings on left peg.`
In RViz enable the MotionPlanning display's Scene Geometry / Show Scene Geometry
setting if needed. Compare with Gazebo. Do not execute a trajectory at this stage.

Offline validation completed: both packages built; installed launch descriptions
constructed; both expanded wrappers contain one control backend and the 17 mm
base offset; Gazebo SDF validation passed. Meshes have closed, consistently wound
surfaces, correct dimensions and expected volume within tessellation tolerance.
MoveIt/FCL checks found home collision-free with the mount allowance; a 4 mm-radius
probe cleared each ring hole and collided with each ring's material. Actual
Gazebo appearance, concave-mesh contacts and service-based scene application remain
to be checked at runtime. No simulator was started during implementation.

Reading: [Gazebo SDF worlds](https://gazebosim.org/docs/harmonic/sdf_worlds/)
and [MoveIt planning around objects](https://moveit.picknik.ai/main/doc/tutorials/planning_around_objects/planning_around_objects.html).
