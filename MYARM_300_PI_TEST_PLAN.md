# myArm 300 Pi experimental test plan

## Resume in a later session

> Read MYARM_300_PI_TEST_PLAN.md, ACTIVE_WORKFLOW.md, and the relevant entries in SESSION_HISTORY.md. Start test [ID] on our physical myArm 300 Pi. Before any motion or benchmark implementation, present the procedure, required setup, safety prerequisites, measurements, dataset fields, and plots for operator review. Begin with T00 if the active execution path and thresholds have yet to be verified.

The setup uses a ROS 2 Jazzy and MoveIt laptop, Raspberry Pi execution with an SDK-based command path, a custom gripper, and a measured Hanoi board. Verify the installed software and hardware before drawing conclusions. The initial audit is read-only and can be done with the gripper unmounted.

## Tests and goals

| ID | Test | Goal |
|---|---|---|
| T00 | Read-only execution, threshold, and logging audit | Trace the active laptop-to-Pi-to-arm pipeline. Identify installed SDK and firmware evidence, command preparation, completion and stop logic, and available logs. Verify where the 5° waypoint threshold is used and whether a separate runtime abort check exists. Record the source, units, timing, and consequences of each check. |
| T01 | Stationary feedback | Measure SDK query latency, feedback intervals, missing or invalid readings, and reported variation while the arm holds a known pose. Establish whether sensor timestamps or sample freshness are observable. |
| T02 | Stop and cancellation | After inspecting the software and obtaining operator approval, verify physical stop behavior during a small, validated move. Measure stopping time and residual travel where observable, and determine what happens to pending commands. |
| T03 | Online goals and feedback | Send individual live goals, then a short sequence with each goal completed before the next. Measure acknowledgement where exposed, motion start, feedback gaps, completion, and agreement with the achieved endpoint. |
| T04 | Individual joint response | Characterize all seven joints, including Joint 2, using conservative positive and negative displacements. Measure achieved motion, overshoot, settling, and the smallest reliably achievable move. |
| T05 | Joint endpoint accuracy and repeatability | Repeat equivalent point-to-point motions from verified starts. Measure signed final error, variability, and completion rate across trials. |
| T06 | Approach direction | Reach the same target from opposing directions. Compare settled joint feedback and physical fingertip positions for direction-dependent bias. |
| T07 | Static holding and gravity-dependent behavior | Compare reported joint and independently measured fingertip drift over a fixed holding period in representative compact and extended poses. |
| T08 | Multi-joint synchronization | Compare normalized joint progress during coordinated moves with the intermediate configurations assumed by the waypoint validator. Record the observed range of progress differences. |
| T09 | Pi-local versus laptop-driven execution | Run equivalent moves with matched commands and starting conditions. Compare timing, feedback availability, completion results, and endpoint error. Record clock uncertainty for cross-device comparisons. |
| T10 | Command handling and update rate | If a different execution strategy is worth evaluating, and after T02, test how the controller handles consecutive or overlapping targets and changing command intervals. Determine whether targets are queued, replaced, ignored, or delayed. |
| T11 | Physical fingertip accuracy | Use an independent reference at representative Hanoi pegs and heights to measure horizontal and vertical error, repeatability, and orientation where observable. Record measurement uncertainty. |
| T12 | Kinematic model and tool validation | Compare measured fingertip poses with forward kinematics from the reported joints to quantify discrepancies involving base alignment, model geometry, tool mounting, or compliance. |
| T13 | Gripper-only characterization | Measure physical opening, actuation time, grasp repeatability, ring displacement, slippage, and release. Verify available feedback and weigh the gripper assembly and rings for payload accounting. |
| T14 | Payload sensitivity | After reliable grasping is established, compare selected benchmarks with and without a ring. Measure changes in endpoint error, drift, synchronization, settling, and cycle time within verified load limits. |
| T15 | Representative MTC trajectory tracking | Compare the original planned reference, actual SDK targets, and reported motion. Quantify geometric path deviation, timing error, endpoint error, and completion. |
| T16 | Hanoi grasp and placement tolerance | Use measured ring, peg, and gripper geometry and controlled trials to establish tolerable horizontal, vertical, and angular misalignment. Start with static measurements and collision-checked offsets. |
| T17 | Repeated representative Hanoi transfer | Record success by approach, grasp, lift, carry, placement, and release stage. Use errors, failed trials, and elapsed time to review execution thresholds and establish a manipulation baseline. |
| T18 | Complete seven-transfer Hanoi run | After representative transfers are reliable, assess complete-task success, cycle time, and where errors or failures accumulate. |
| T19 | Operating conditions and endurance | Log operating time and available verified diagnostics from the start. Defer dedicated warm-up and endurance comparisons until core characterization is complete. |
| V01 | Camera and marker measurement validation | Calibrate the fixed C270, determine its pose relative to the robot base, measure the board and gripper marker offsets, and check visibility, jitter, and accuracy against independent physical references. Validate all three peg positions in RViz. |
| V02 | Vision-guided pre-grasp correction | At a settled hover above the small ring, estimate lateral gripper-to-target error and evaluate a bounded correction before descent. Compare matched trials with and without correction using independent alignment measurements, grasp success, and added cycle time. |
| V03 | Continuous visual servoing feasibility | If V02 improves results and the live interface supports predictable updates and stopping, assess whether continuous corrections improve alignment or cycle time enough to justify the change. |

## Thesis records

For each test, record the procedure, starting conditions, software and firmware versions where verified, trial count, measurement uncertainty, and raw data. Preserve requested plans, transmitted commands, controller reports, and physical measurements as distinct records. Log failed and interrupted trials and label unavailable fields. Report the internal controller reference only if it can be observed.

Keep machine-readable data and publication-ready figures with units, captions, and an explanation of what each result supports. Use plots suited to the decision, such as commanded and reported joints over time, feedback interval distributions, normalized joint progress, endpoint error distributions, and paired alignment results for V02. Record the evidence used to justify threshold changes and the camera accuracy requirement.

Keep the initial baseline independent of camera pose estimates. The C270 can record supplementary video. Review procedures with the operator before physical motion, and verify physical stopping before testing overlapping commands. Use the existing verified command and validation path where it supports the experiment.
