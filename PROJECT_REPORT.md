# Cumulative project report — myArm 300 Pi Tower of Hanoi

This document is the cumulative technical record for the diploma thesis project.
Append a dated section at the end of each work session. Preserve previous results;
record corrections explicitly. SESSION_HISTORY.md is the operational continuation
record. Measurements, user observations, documentation claims and interpretations
are distinguished below. Software tests are not evidence of physical performance.

## Project objective

Develop a seven-degree-of-freedom Elephant Robotics myArm 300 Pi system that plans
and eventually executes the seven legal transfers of a three-ring Tower of Hanoi
puzzle. The intended progression is validated modeling and planning, physical
arm-motion dry runs, tool/gripper integration, and later camera-based localization.
Moving the arm through nominal transfer poses without a gripping mechanism does
not relocate physical rings.

## Retrospective baseline through 12 November 2026

This baseline summarizes the existing SESSION_HISTORY.md. It is not a claim that
these experiments were repeated on 13 November.

The robot description was packaged for ROS 2 Jazzy, visualized in RViz, and
configured for MoveIt. A collision-mesh unit discrepancy was diagnosed: original
DAE visuals declare millimeters, whereas rendering and the collision loader did
not produce consistent results from the same scaling configuration. Collision
geometry was converted to meter-based STL with axis compensation and checked
using MoveIt's geometric_shapes loader. Visual meshes stayed DAE. Joint geometry
and collision checking were retained rather than bypassed.

The arm planning group uses the base-to-end_effector_link chain. A named home
posture, approximately [0,29,0,-45,0,29,0] degrees, was collision-free in the model
and had a full-row-rank 6-by-7 Jacobian at that endpoint. This does not establish
singularity avoidance along arbitrary paths or hardware calibration.

Positive planning and deliberately colliding-goal rejection were demonstrated.
Timed execution through ros2_control mock hardware was validated. Gazebo robot
spawn, active controllers and selected approach executions were also demonstrated.
Simulation inertias are approximations, not CAD-derived physical measurements.

The final modeled environment uses a shared support plane at world Z=0. The robot
stands on a 0.195 by 0.195 by 0.017 m platform. The solid Hanoi table has dimensions
X=0.20, Y=0.30, Z=0.10 m, center (0.23,0,0.05), and near edge X=0.13 m. Peg centers
are X=0.19, Y=+0.10/0/-0.10 m; diameter 0.013 m, height 0.08 m, tops Z=0.18 m.
The large/medium/small rings have outer diameters 0.10/0.085/0.07 m and inner
diameters 0.08/0.065/0.05 m, each 0.02 m thick. Initially all rings are on the left.
Ring collision meshes retain their holes. These are model coordinates; actual
physical placement and tool references still require verification for execution.

MoveIt Task Constructor produced a connected seven-transfer plan with logical
stack-dependent heights and virtual attach/detach operations. The user inspected
and approved the full RViz preview. The seven transfers were not executed on
hardware, and the full seven-transfer task was not executed in Gazebo. The user
chose to stop additional Gazebo development and begin real-robot integration.

## 13 November 2026 — Hardware feedback and trajectory-interface commissioning

### Objective and scope

Establish laptop-to-Pi robot access, display measured joint states in RViz, connect
MoveIt to a retained execution interface, and begin physical commissioning toward
home and the eventual seven-transfer dry run. The session ended with unresolved
tracking and communication failures. Home and the puzzle sequence were not
completed.

### Experimental environment

| Component | Recorded configuration | Evidence |
|---|---|---|
| Laptop | Ubuntu 24.04, ROS 2 Jazzy | Prior workspace baseline and local runtime |
| Pi | Ubuntu 20.04.4 LTS, ARM64, kernel 5.4.0-1129-raspi | User-pasted system commands |
| Pi Python | 3.8.10 | User-pasted version output |
| Pi ROS installations | Noetic and Galactic; Galactic sourced | User-pasted directory/environment output |
| Robot SDK | pymycobot 3.1.9 | User-pasted pip metadata |
| Serial connection | /dev/ttyAMA0, 115200 baud | Device listing, manufacturer source, successful queries |
| Network | SSH to er@192.168.0.3; local forwarding on port 8765 | Commands, process inspection and HTTP responses |

The user can access the Pi directly and by password-authenticated SSH. The
assistant did not receive the password. Previous user experiments, including
myarm-executor-0.4.0 and old JSONL execution logs, were excluded from the retained
implementation. No operating-system, ROS or SDK upgrade was performed.

### Architecture decision and rationale

Planning and visualization remain on the Jazzy laptop. A Python service on the Pi
uses the existing SDK to communicate with the robot. The laptop communicates with
that service over HTTP carried through an explicitly configured SSH tunnel. This
avoids making Galactic/Jazzy ROS interoperability or a Pi system upgrade an
initial dependency.

The manufacturer documents joint-target commands with speed settings and feedback
queries, but the reviewed interfaces did not establish a complete timestamped
trajectory-upload API. Sequential queue and latest-command modes are documented;
queue capacity, precise interpolation behavior and timing guarantees were not
established. [Manufacturer API documentation](https://docs.elephantrobotics.com/docs/myarm-pi-300-en/7-ApplicationBasePython/7.2_API.html)

The inspected manufacturer ROS slider example forwards joint targets at a fixed
SDK speed setting; it is not a monitored FollowJointTrajectory implementation.
The inspected follow_display example releases servos during initialization and
therefore was unsuitable as an unchanged read-only feedback tool.
[Slider source](https://github.com/elephantrobotics/mycobot_ros2/blob/83d4d10db552edf8940e4d79bec186aeaa880b4a/myArm/myarm_300/myarm_300/slider_control.py),
[feedback example source](https://github.com/elephantrobotics/mycobot_ros2/blob/83d4d10db552edf8940e4d79bec186aeaa880b4a/myArm/myarm_300/myarm_300/follow_display.py).

The retained laptop bridge exposes FollowJointTrajectory, matching the action
interface already configured in MoveIt. This interface provides a standard place
for execution feedback, cancellation and terminal results; it does not supply
missing firmware motion capabilities. [ROS trajectory controller documentation](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)

### Retrospective based on the physical benchmarks

If the laptop and Pi had both run Galactic, MoveIt could have sent whole
`FollowJointTrajectory` goals directly to a standard `JointTrajectoryController`
on the Pi. This would have simplified ROS integration. The controller would
handle interpolation, feedback, tolerance checks, and action cancellation. A
myArm `ros2_control` hardware plugin would still be needed to read joint
positions, send position setpoints, and handle serial communication faults.

The December 3 benchmarks support keeping serial I/O and the controller loop
on the Pi. Stationary SDK feedback sustained about 10 Hz with 1,800 valid
responses out of 1,800 requests. Laptop HTTP polling over SSH had substantially
more variable latency. In the single-J1 trial, `send_angles()` returned in
12.6 ms, J1 first entered the ±0.5° band at 676 ms, and the all-joint settle
check timed out because J2 reported a +0.97° shift despite an unchanged target.
The cause of the J2 shift remains unresolved. [Benchmark results, T01–T03](benchmarks/RESULTS.md)

The segmented runner waited for each waypoint to settle. These trials therefore
leave the usable setpoint streaming rate, firmware behavior when a new setpoint
arrives during motion, and physical stopping latency unverified. The stop
trials recorded stop requests after settle timeouts. Using the standard
controller would have reduced custom execution code. Completing the physical
project would still have depended on characterizing tracking and stopping on
the arm. [Benchmark results, T02](benchmarks/RESULTS.md#t02--stop-and-cancellation)

#### Galactic on both the laptop and Pi

With Galactic on both machines and working DDS discovery and communication,
MoveIt and MTC would run on the laptop and send complete action goals to the Pi.
The Pi would run `ros2_control`, schedule trajectory execution, and handle
hardware I/O locally. The HTTP bridge and SCP transfer would be unnecessary for
normal online execution.

| Component | Role |
|---|---|
| Arm planning group and `JointTrajectoryController` | Execute timed trajectories for the seven arm joints through `FollowJointTrajectory`. |
| Gripper planning group and gripper controller | Execute open and close goals. The Thor hardware interface maps those goals to calibrated PWM values. |
| `joint_state_broadcaster` | Publish measured arm joint positions on `/joint_states`. Any modeled gripper position should be distinguishable from measured feedback. |

MTC would coordinate the approach, grip, lift, and release stages. The Pi would
still need a myArm hardware interface for measured joint positions, serial
position commands, and communication faults. The arm's ability to track streamed
setpoints and stop during motion would still need hardware verification.

Use Galactic's `rosbag2` to record topic data such as `/joint_states` and
available controller feedback for analysis. Galactic lacks native action replay.
For disconnected execution, keep a checked plan on the Pi. A local runner can
validate the current start state, submit the arm and gripper action goals in
order, and wait for each result before advancing. The existing JSON format can
serve as the offline plan. [ROS 2 recording and playback documentation](https://github.com/ros2/ros2_documentation/blob/rolling/source/ROS-Framework/interfaces/Working-with-interfaces/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data.rst)

### Retained implementation

All files are under `src/hanoi_robot_interface/scripts/`:

| File | Role |
|---|---|
| pi_feedback_server.py | Loopback HTTP service; motion disabled unless explicitly armed with execution settings |
| robot_worker.py | Sole SDK/serial owner; local sampling, validation/execution coordination, heartbeat and cancellation state |
| laptop_feedback_node.py | Polls feedback, converts degrees to radians, checks sample age, publishes /joint_states |
| trajectory_validation.py | Structural, timing, numeric, reference-bound and starting-state checks |
| validate_planned_trajectory.py | Captures a newly published RViz plan and requests validation only |
| trajectory_execution.py | Locally schedules original targets, reads measured tracking, requests stop on failure, verifies final position |
| hardware_trajectory_bridge.py | ROS action server forwarding one execution request, feedback, heartbeat, cancellation and result |

This is currently a source directory, not an installed ament package: no package
manifest or installation rules were added. Scripts run directly using Python.
Pi-side runtime files were copied to /home/er; laptop ROS scripts remain in the
workspace. Source changes were reviewed and approved before application.

The Pi serves cached measured feedback during execution so HTTP request threads
do not compete for serial replies. Sample age is calculated from local monotonic
time and incorporated conservatively into laptop timestamps. A missing or stale
sample stops ROS publication; RViz can retain an old displayed pose.

The execution module requires enabled-servo and latest-command-mode queries to
return 1. It does not enable/release servos, change calibration or limits, or
silently select a mode. Targets are scheduled on the Pi clock; interpolated
references are used for monitoring. Physical firmware interpolation, SDK speed
mapping and stopping response remain experimental uncertainties.

### Stationary feedback and visual correspondence

The initial direct SDK test returned 10 valid, identical seven-angle samples.
Query durations were 14.2-16.4 ms. The starting vector in degrees was:

`[-77.69, 88.76, 1.31, -80.41, 1.05, -10.37, 70.66]`

The user confirmed RViz matched the physical posture. This supports the chosen
mapping at that configuration, but does not independently prove all signs, zero
references or ranges. Firmware queries returned system 1.2 and Atom 1.0; a basic
version value of -0.1 was not accepted as a valid version identification.

### Communication experiments

| Experiment | Result | Interpretation |
|---|---|---|
| Pi-local HTTP, 30 requests | 30/30; total request time 12.2-26.5 ms | Local SDK/service worked over this short run |
| Laptop HTTP through SSH, initial 30 requests | 26/30; four consecutive 0.5-second timeouts | End-to-end delays exceeded the client deadline |
| Initial ping, 50 packets | 0% loss; avg 22.199 ms; max 275.404 ms | Variable network latency existed independently of HTTP |
| Ping after Pi power save disabled | 0% loss; avg 14.014 ms; max 214.806 ms | Lower average in one short comparison; spikes persisted |
| Subsequent laptop HTTP short run | 30/30; 39.0-226.9 ms | Short-run improvement, not sustained reliability |
| ROS feedback rate, 30-second sample | Approx. 4.66 Hz average; max interval 0.99 s | Irregular delivery below the nominal 5 Hz |

Pi wlan0 power saving was initially on and was disabled by the user using iw.
Both devices used RoboticsLab channel 36, with reported signal levels around
57-58%; the Pi link reported -62 dBm. Laptop iw was unavailable. Longer adapter
logs still recorded timeouts and multi-second recovery intervals; the network
problem was not solved by the short successful test.

Power saving can defer wireless reception, making it a reasonable comparison
variable, but this session did not establish it as the sole cause.
[Linux Wireless documentation](https://wireless.docs.kernel.org/en/latest/en/users/documentation/dynamic-power-save.html)

### Joint-limit source discrepancy

The URDF and historical/current manufacturer SDK tables approximately agree,
whereas the hardware webpage lists different limits:

| Joint | URDF / reviewed SDK sources, degrees | Hardware webpage, degrees |
|---|---|---|
| J1 | -160 to +160 | -160 to +160 |
| J2 | -70 to +115 | -80 to +80 |
| J3 | -170 to +170 | -165 to +165 |
| J4 | -113 to +75 | -100 to +80 |
| J5 | -170 to +170 | -165 to +165 |
| J6 | -115 to +115 | -110 to +110 |
| J7 | -180 to +180 | -165 to +165 |

These are competing software/documentation references, not verified mechanical
ratings. Exact installed SDK table contents and firmware enforcement were not
independently resolved. The attempted source-inspection command was initially run
on the laptop, where pymycobot was absent. No calibration or limit changes were
made. [Historical SDK table](https://github.com/elephantrobotics/pymycobot/blob/f488b36a4f84f2c727114c18a07d1bba92b37ae4/pymycobot/robot_limit.json),
[current SDK table](https://github.com/elephantrobotics/pymycobot/blob/main/pymycobot/robot_info.py),
[hardware specification](https://docs.elephantrobotics.com/docs/myarm-pi-300-en/2-serialproduct/2.12-myArm/1-HardwareStructure.html).

### Contact diagnosis and departure planning

The initial measured resting pose was rejected by MoveIt's start-state collision
check for joint7/supporting_surface. Offline analysis placed the lowest joint7
mesh point about 4.46 mm below the modeled table plane, while the user described
physical contact. The difference indicates an unresolved modeling, mounting,
calibration or measurement issue; its cause was not identified.

Independent J2/J4 sweeps at 0.1-degree intervals over +/-20 degrees showed that
decreasing J2 and increasing J4 could clear the modeled contact. J2 first cleared
after approximately 2.1 degrees of decrease; a 5-degree decrease gave about 6.58 mm
nominal clearance. J4 required approximately 10.6 degrees of increase. Opposite
directions initially worsened contact. Successful sampled departures did not add
other collisions. These results describe geometry, not actuator performance.

After the first physical lift, the measured posture was collision-free with about
3.28 mm modeled joint7 clearance. This value applied only to that recorded posture;
later encoder changes invalidate reuse of that clearance for the final pose.

### Physical commissioning results

| Attempt | Command/target | Observed outcome |
|---|---|---|
| Direct single-joint lift | J2 88.76 to 83.76 degrees; SDK speed 1 | User confirmed a visible lift and stationary clearance. J2 settled at 85.16, 1.40 degrees short. An empty feedback reply caused a stop request. |
| First timed lift submission | Prepared J2 85.16 to 82.16 over 6 s | Rejected before target commands: starting mismatch 0.880 degrees. |
| Refreshed timed lift | J2 85.86 to 82.86; 61 points over 6 s; SDK speed 5 | Aborted after 1.289 s on 1.010-degree tracking error. Measured J2 86.66 versus reference 85.6498. Stop requested. User reported no visible movement. |
| Further observed saved-goal rejection | Existing saved starting state | Starting mismatch 1.230 degrees; no stop needed because target commands were not sent. |
| Authorized home attempt | Fresh checked 252-point path, 26.258 s | Laptop action aborted on submission timeout. Follow-up proved Pi received and began the goal, then stopped on 1.018-degree tracking error after 0.324 s. Home not reached. |

The refreshed lift's geometry passed 601 collision checks. Its planned peak speed
was 0.9375 degrees/s and acceleration about 0.48088 degrees/s^2. At its abort,
only approximately 0.21 degree of intended J2 change had elapsed. The encoder
increase is not proof of a visibly reversed physical movement; observation and
feedback must remain distinct.

For the home plan, MoveIt reported peak acceleration 0.0500087804169 rad/s^2,
slightly above the validator's 0.05 cap. Timing was uniformly lengthened by
1.050092190330205, with velocity/acceleration arrays scaled consistently. Joint
positions were unchanged. All 669 additional collision samples, at no greater
than 0.25-degree spacing in any joint, were clear. Final targets matched the named
home within approximately 0.001 degree. These checks did not prevent the later
hardware tracking failure.

The final physical execution settings were SDK speed 5, path tolerance 1 degree,
goal tolerance 0.5 degree, lateness allowance 0.08 s, feedback-query deadline 0.5 s,
heartbeat expiry 2 s and goal settling allowance 2 s. The user changed the timing
allowances from initial values of 0.05/0.2 s. SDK speed is not a calibrated angular
velocity. These settings are recorded for reproducibility, not endorsed as verified
hardware parameters.

### Critical correction: timeout did not establish non-delivery

The laptop bridge logged:

`Execution failed: timed out. Submission may be uncertain; no execution retry was sent`

An immediate Pi query returned idle with no execution ID and unchanged readings.
A later query returned execution ID `4ca320c7b49f4d7ca53168a878b1973a`, terminal
failure, and stop_requested=true. The Pi had entered execution and measured a
tracking error of 1.018 degrees after 0.324427319 s. J2 was 87.27 degrees while the
reference was approximately 86.25210927 degrees.

Thus, an HTTP timeout and a single idle observation did not establish that the
submission would never arrive. The retained design avoids automatic execution
retries, but reliable request identity, acknowledgement and delayed-submission
handling still require work. Submission deadlines should be distinguished from
runtime feedback/heartbeat deadlines. This is a demonstrated lifecycle limitation,
not merely a hypothetical failure case.

The final recorded fresh angles were:

`[-78.31, 87.27, 1.31, -81.03, 1.31, -10.63, 70.4]` degrees.

No further goal was submitted. Stop requests were issued by the executor; physical
stop latency and independent stop confirmation were not characterized.

### Software verification

| Suite | Recorded checks | Evidence boundary |
|---|---:|---|
| Trajectory validator | 26 | Numeric/structural acceptance and rejection |
| Initial HTTP validator | 21 | Fake SDK, localhost requests and upload failure handling |
| In-memory execution prototypes | 17 + 6 | Simulated clock, actuator lag and fault scenarios |
| Exact retained execution module | 26 | Fake SDK; ideal home simulation used 218 commands and 470 feedback checks |
| Worker/service integration | 19 | Real threads/HTTP with fake serial hardware; ownership, busy handling and control responsiveness |
| Sample-age adapter draft | 8 | Isolated ROS domain 194; timestamp age and rejection/recovery |
| ROS action bridge | 16 | Real ROS action messages in isolated domain 198, fake Pi hardware |

Relevant suites were rerun against applied source files. Counts overlap across
reruns and must not be added as independent tests. Python 3.8 grammar checks were
also performed. Passing fake-hardware tests established software behavior under
the modeled conditions; it did not validate SDK/firmware tracking or a physical
trajectory. The hardware experiments demonstrated that this distinction matters.

### Artifacts and evidence locations

Primary laptop logs are under `/home/velissariosvvs/.ros/log/`:

- `python3_20049_1794579135836.log`: actual bridge submission timeout.
- `python3_19979_1794579102997.log`: feedback timeout and sample-age warnings.
- `move_group_20017_1794579120437.log`: later planning session.
- `move_group_14955_1794574883968.log`: prior planning and stale-state warning.
- `move_group_10078_1794567626053.log`: initial contact and rejected candidate paths.

Some Pi status results existed only in terminal/tool output; their essential
values and execution identifiers are transcribed here and in SESSION_HISTORY.md.
Logs from isolated tests explicitly containing simulated failures must not be used
as evidence of physical failures.

Temporary artifacts under `/tmp/hanoi_worker_review/`,
`/tmp/hanoi_action_bridge_review/` and `/tmp/hanoi_commissioning/` include test
scripts, patches and trajectory JSON. They may disappear and are not retained
runtime dependencies. Saved trajectories must not be executed automatically: their
starting posture and scene can become stale.

### Limitations and next session

1. Investigate commanded-versus-measured J2 behavior before another physical goal.
   Deadband, backlash, load, encoder/calibration conventions, SDK decoding and
   command-mode behavior are hypotheses, not established explanations.
2. Resolve delayed submission/acknowledgement and ongoing network interruptions.
   Do not infer non-delivery from timeout or automatically retry an execution.
3. Establish practical tracking, completion and stopping behavior with measured
   hardware evidence. Do not widen tolerances merely to make a failed test pass.
4. Reconcile physical limits and model/tool/scene fidelity. Final actual contact
   with the supporting surface must be checked again; old clearance is not current.
5. The seven-transfer MTC launch still selects Gazebo description and simulated
   time, and the task source remains planning-only. Hardware launch/execution and
   dry-run scene semantics remain future reviewed work. Virtual ring relocation
   cannot be treated as physical relocation.

At the session-end inspection, 13 November 2026 16:40:27 Europe/Athens, no relevant
laptop service/tunnel, adapter, bridge, RSP, MoveGroup or RViz processes remained.
Remote Pi process state was not independently queried after shutdown. Begin the
next session with read-only inspection and motion disabled; obtain explicit
permission for a concrete new physical attempt.

### Source integrity at handoff

SHA-256 values identify the local source reviewed at session end:

| File | SHA-256 |
|---|---|
| hardware_trajectory_bridge.py | `22e5c7f7d4014951e5e93e2cfd166ae810148c45dd635d0d5f183ee9cdf6ab6c` |
| laptop_feedback_node.py | `7e02469acf784f29a1bc3fbb7d600a26868b56e81b2da80d81ab1bdf55220e1e` |
| pi_feedback_server.py | `02d6950d51dd76644c67bfd8c64dd7043365633e1ad43e3e485a71e4f7c9a9e9` |
| robot_worker.py | `3225792b526a469c357bf81799e29ab9c467f92c0481893fe5296156dd82b2be` |
| trajectory_execution.py | `ed88ad7480df811a9cead9fe8933843f93f65b25692a8277debd9c06a9279679` |
| trajectory_validation.py | `ceff5ed8ad60e5d32d20dfbe71671af72860b681926fdc44cccd0f66c1c2a442` |
| validate_planned_trajectory.py | `55ea8b0da280f8e15d2fd150ff930fdad909a33e19d1b0b84e31c2934d5fc4f6` |

## Future session entries

Append each future dated section below, describing the objective, methods,
observed results, decisions, source changes, validation, limitations, corrections
and references. Preserve this session's unsuccessful outcomes as engineering
findings rather than retrospectively describing them as successful execution.

## 2026-11-19 — Seven-transfer physical dry run

The operator confirmed that the physical arm completed all seven Tower of
Hanoi transfers in a single run with the rings removed. The reviewed package
`puzzle-20261119-161731/` has 43 stages, including the initial positioning
move, and uses 15 mm of additional horizontal peg clearance. The saved package
checksum and its recorded upstream MTC export hash both matched. No local copy
of the Pi execution JSONL was found, so timing and encoder error for individual
stages could not be verified. See [session history](SESSION_HISTORY.md) and
[hardware workflow](CURRENT_FILES_AND_COMMANDS.md).

## 2026-11-20 — Loaded-board simulation and physical gripper preparation

### Simulation result

The Thor gripper was modeled at `end_effector_link` with articulated jaws
and CAD fingertip collision geometry. The simulated playing surface was set
level with the mounting platform at Z=0.017 m. MoveIt Task Constructor
replanned the loaded puzzle from a synthetic joint state at launch. The RViz
playback node rendered the resulting arm trajectories, jaw trajectories and
disk attachment/release events.

The final grasp closes across the near ring wall, with one pad inside the hole
and one outside. The configuration uses a 7° tilt and a 13 mm approach and
release gap. The straight-down radial approach hit the modeled peg, and the
15° trial could not reach the low middle-peg placement. The final solution
contained 42 arm segments and 14 timed jaw segments. Forward kinematics
placed the selected contact points within 1 mm radially of the intended ring
surfaces, and the final disk centers on the right peg were Z=0.027 m,
0.047 m and 0.067 m. The operator confirmed the revised RViz motion.
See [asset provenance and preview instructions](assets/thor-gripper/README.md).

### Hardware status and next milestone

The FT5116M gripper is physically mounted on joint 7, and the operator's
latest report is that the jaws are closed. The arm's Raspberry Pi 4 Model B
Rev 1.5 runs Ubuntu 20.04.4 and has a separate power supply. The operator
reported the servo's red and brown leads connected to the external +5 V
and negative terminals. The proposed control path is GPIO18 (physical
pin 12) with a shared reference at Pi physical pin 6 (GND). The actual
signal and ground wiring, bench output state and pin availability remain
unverified. No gripper actuation or loaded-disk transfer was reported.

The first action next session is to check PWM tool availability on the
**Pi** by running `command -v pigpiod pigs` at the `er@er` prompt. A blank
result on the laptop established nothing about the Pi. Then verify the
wiring with power off and prepare a supervised servo-only test in place.
The installed linkage cannot be disconnected, so the servo's nominal
neutral pulse must not be treated as a verified safe jaw setting. Measure
the opening and grip settings and update the model from measured mounting
and board geometry before attempting one small-disk transfer. Full hardware
execution requires extending the Pi package beyond its existing seven-joint
arm stages to include the calibrated gripper commands and grasp confirmation.
See [the hardware handoff](SESSION_HISTORY.md) and the
[FT5116M specification](https://www.gotronic.fr/pj2-fb5116m-2898.pdf).
