# Session handoff · 14 December 2026

## Start here next session

The user prioritized testing MTC movements in MuJoCo before camera work.
The eventual real robot must use ROS 2 controllers and the
`control_msgs/action/FollowJointTrajectory` actions for the arm and hand.
Keep hardware offline unless explicitly requested.

- The user ran the offline exporter with the existing `thor-preview` image
  on the laptop. The ignored `log/approach.json` contains 100 points from
  the first MTC approach, duration 9.867828 s. See [workflow](ACTIVE_WORKFLOW.md#replay-the-first-mtc-approach-in-mujoco).
- Headless MuJoCo replay passed with no detected robot contacts. Peak
  joint error was 0.027°, final TCP tracking error below 0.001 mm relative
  to the commanded pose in the same model. TCP world XYZ was approximately
  (159.178, 99.968, 203.004) mm. No ROS action server, grasp, camera,
  interactive viewer or real hardware was tested in that run.
- The separate analytical IK regression passed all seven transfers again.
  The laptop venv now has OpenCV 5.1.0 and detected synthetic ID 4.
- The two existing unstaged experiments below remain separate. The image
  predates the planner changes. Docker requires the user's laptop sudo.
- The user watched the approach and exported the first complete transfer
  with `bash scripts/export_transfer.sh`. The workspace rim-grasp planner
  produced 10 arm and hand segments. Headless replay of the ignored file
  `log/transfer.json` passed in 60.380 simulated seconds. Peak arm tracking
  error was 0.036°. Two-sided contact held through all 7790 carry steps.
  The table supplied positive contact force on all 20 lowering steps with
  one finger off the ring. Small ring center error was 0.26 mm on the right
  peg. Medium and large remained on the left. Stage boundaries differed by
  up to 0.091 mrad. Replay accepts up to 0.1 mrad without editing commands.
  Synthetic tests rejected a missed grasp and discontinuous arm start.
- First check is to watch the saved transfer on the laptop with
  `.venv/bin/python simulation/hanoi.py --transfer log/transfer.json --view`.
  See [workflow](ACTIVE_WORKFLOW.md#replay-the-first-complete-mtc-transfer-in-mujoco).
  Then test the next transfer in continuous physics. A complete seven-move
  MTC solution, ROS 2 controller execution, camera feedback and physical
  validation remain open.

## State to verify

- Repo `~/galactic_ws`, branch `develop4`. Simulation commit `6e4e3e1`
  reached GitHub via `de2a739`. At handoff preparation there were two
  pre-existing, unstaged experiments in `ACTIVE_WORKFLOW.md` and
  `src/hanoi_task_planning/src/small_ring_transfer.cpp`. Inspect the current
  diff. Preserve them and keep them separate from the perception work.
- [MuJoCo](simulation/hanoi.py) runs on the laptop. From the repository root
  use `.venv/bin/python simulation/hanoi.py` for the headless test, or add
  `--view` for the viewer. See [README.md](README.md) for installation.
  Local outputs `log/hanoi-seven.mp4` and `log/thor-grip.png` are ignored.
  All seven moves passed with two-sided contact during transport and the
  correct final stack. The moving rings have free joints. This is a standalone
  analytical IK solver with sampled rim angles. It reads simulated positions
  directly and does not execute MTC trajectories.
- Keep the 72 mm platform, Galactic Thor meshes, single powered hinge,
  five mimic joints and 112 mm TCP. The older robot_ws uses 115 mm.
  Contact geometry, friction, mass and actuator gains are simulation
  approximations. The finger meshes replaced early thin box fingers.
- [Galactic workflow](ACTIVE_WORKFLOW.md) covers the domain 43 mock arm and
  hand and domain 44 planning-only preview. Individual arm and jaw commands
  worked. The last isolated MTC test generated solutions for transfers 1–4,
  then failed to connect the fifth carry. It produced no complete plan.
  The local Docker preview image predates the experimental planner changes.
  Do not assume the containers are running. The user's reference paper is
  `~/Downloads/MoveIt! Task Constructor for task-level motion planning.pdf`.
  Review it when returning to MTC.

## Physical references found in myarm_ws

These paths are on the laptop, outside this repository. Read them for
measurement context. The detailed log includes superseded measurements.

- `~/myarm_ws/CAMERA_SESSION_HISTORY.md` summarizes the latest calibration.
- `~/myarm_ws/benchmarks/camera-calibration/2026-12-08/README.md` contains
  the full lab record. Use its **Reframed camera and ring-free peg check**
  section. In the same directory, `table-ring-free.jpg` is the latest
  reference. `table-marker-id4.jpg` is an earlier camera position.
  Host OpenCV 4.6 detected ID 4 in both 1280 × 720 images this session.
  OpenCV was subsequently added to the MuJoCo environment.
- `repeat-02/` contains the 21 calibration frames and `validation-01/`
  the 12 held-out views. The local [calibration scripts](camera_calibration/)
  support capture and intrinsic fitting. Checker cells measured 272/9 mm
  horizontally and 205/7 mm vertically.

### Marker and board

The camera faces the robot across the board. The marker is on the
camera-facing side of the peg row, approximately on the robot centerline.
Its robot-facing edge was reported parallel to the mounting plate.
Use OpenCV **DICT_4X4_50, ID 4**. The square including its black border
is **30 mm** across. The 6 mm white margin on each side makes a 42 mm
print. Use 0.030 m for pose estimation. The backing lifts the printed face
about 2–3 mm above the wood.

Distances below are in millimetres. Base +X points toward the board and
camera, +Y toward camera-right, +Z upward. The model's `base` origin is
72 mm above `world`. Translation along X and Y is unchanged.

| Quantity | Lab notes | Current [simulation scene](src/hanoi_moveit_config/config/hanoi_world.sdf) |
|---|---:|---:|
| Base center to robot-facing board edge | 75 | 130 |
| Edge to middle peg center | 60 | 60 |
| Middle peg X | 135 by ruler, about 140 by camera | 190 |
| Nominal peg spacing | 100 | 100 |
| Peg diameter × height | 13 × 80 | 13 × 80 |

Use the corrected 75 mm reading (50 + 25), which supersedes 125 mm.
The provisional marker center in `base` is (226, 0, 28) mm. Its X comes
from 75 + 130 to the white edge + 6 margin + 15 half-width. The direct
marker-to-middle-peg reading was about 86 mm, versus 91 mm from chained
measurements. The recorded physical marker face Z was 28 mm in `base`,
so the peg-foot plane was estimated at 25.5 mm. The simulation instead
has a 100 mm world tabletop, or 28 mm in `base`, before marker backing.

**Keep the two layouts separate.** In the working simulation, place a
virtual marker relative to the tabletop using the measured board-edge
offset (151 mm to center, giving world X ≈ 281 mm and Z ≈ 102.5 mm).
Treat that placement as a simulation hypothesis. Verify visibility and
fit the camera to the chosen layout. Keep the 55 mm shift explicit.
Do not silently replace the working scene or use one layout's camera
transform as ground truth for the other. The simulated `peg_left` is
+Y and appears on camera-right. Identify pegs by coordinates.

### C310 camera model

Use 1280 × 720 RGB. The repeat-02 fit gave fx = 1140.29, fy = 1137.69,
cx = 619.86, cy = 366.87 pixels. OpenCV distortion (k1, k2, p1, p2, k3)
is (0.06329933, 0.09642695, −0.00385767, −0.00034991, −0.01202868).
Use zero distortion on ideal pinhole renders unless distortion has been
explicitly simulated. Account for OpenCV optical axes (+X right, +Y down,
+Z forward) versus MuJoCo camera axes (+X right, +Y up, looking along −Z).

Provisional optical-to-base transform for the **latest physical frame**,
with translation in metres, copied from the calibration log

```text
-0.02351175   0.74670229  -0.66474273   0.39296603
 0.99972231   0.01861106  -0.01445415   0.01534232
 0.00157862  -0.66489798  -0.74693252   0.25667559
 0            0            0            1
```

The marker fit was 0.277 px RMS. Manual camera-left to camera-right
peg-foot pixels (239,252), (578,248), (918,241) yielded approximate
base XY in mm (145,−102), (140,−3), (135,99). The 10 mm X spread and
roughly 5 mm middle-peg discrepancy need independent measurements.
Recheck marker orientation, height, outer peg offsets and camera mount
in the lab before using estimates for hardware.

## Approved perception workflow

1. Keep the current headless test as a baseline. Add a fixed RGB camera
   and correctly oriented, detectable marker. Compare an unoccluded render
   with the ring-free lab frame. Confirm the dictionary, ID and corners.
2. Refine corners, use IPPE square pose candidates and refine the best
   physically consistent pose. With T_A_B mapping B into A, compute
   T_base_camera = T_base_marker × inverse(T_camera_marker). The marker's
   base pose must be independently known. If the board moves, its marker
   alone cannot determine both the new board pose and the camera's base pose.
3. Estimate peg locations from RGB rays and the peg-foot plane. Compare
   estimates with simulator truth in one frame, report per-peg errors in mm
   and repeatability. Validate a changed camera pose and reject ambiguous
   or missing detections. No hardware commands during this milestone.
4. Detect rings using color and contour or ellipse fitting. Use stack height
   for the projection plane. Depth, segmentation and simulator poses are
   evaluation references only in perception mode. Preserve the existing
   direct-state demo as a separate regression test.
5. Share perception between rendered RGB and C310 frames. Feed estimated
   poses into the planning scene, select one legal transfer, plan, execute
   in simulation, observe again and verify before continuing or replanning.
   Demonstrate one pickup and placement before all seven. Keep MTC planning
   and MuJoCo execution integration an explicit future step.
