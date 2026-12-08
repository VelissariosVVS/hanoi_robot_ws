# myArm 300 Pi benchmark results

Recorded December 3, 2026. The test definitions are in [MYARM_300_PI_TEST_PLAN.md](../MYARM_300_PI_TEST_PLAN.md). Physical trials used the arm without the gripper. The recorded angles are SDK reports. Physical endpoint accuracy, sensor sample freshness, and the causes of the observed errors require separate measurements.

## T00 — Execution, thresholds, and logging audit

The laptop plans and checks trajectories in MoveIt. The standalone Pi runner sends position targets through pymycobot on `/dev/ttyAMA0` at 115200 baud. The Pi reported pymycobot 3.1.9. Hashes matched for the deployed empty-board puzzle executor and its shared runner. The Pi home-directory approach runner, shared executor, and feedback reader differed from their workspace copies, so the approach findings below use inspected Pi source.

- The **5° check** limits the largest joint change between consecutive approach waypoints before dispatch.
- While moving, the approach executor checks each reported joint against its segment endpoints expanded by **2°** on each side.
- Settling requires **five consecutive readings** within the endpoint tolerance and **at most 0.1° spread** per joint across those readings. Intermediate targets use **±2°**. The final target defaults to **±0.5°**.
- The waypoint deadline is **2 s**, starting before the SDK call. Failure after dispatch requests `robot.stop()`. The installed SDK sends a STOP protocol command without explicitly requesting a reply.
- Existing logs separate dispatch attempt, SDK call return, reported angles, and terminal result. The SDK call return timestamp measures the host call duration. The logs supply neither a controller acceptance timestamp nor a physical stopping time.

The December 1 return recorded 31 identical angle vectors between 0.026 and 1.976 s after dispatch. J2 ended **+1.138°** from target. The remaining six reported joints were within ±0.5°. The result was a timeout at 2.023 s. This is a separate recording from the +1.23° handoff snapshot.

Artifacts: [return data](t00/thor-return-feedback.csv), [return error figure](t00/thor-return-joint-error.pdf). Firmware versions and independent feedback freshness remain unverified.

## T01 — Stationary joint feedback

Three 30-second trials per pose used a nominal 10 Hz request schedule. Both poses faced the same side. The bent trials started with J4 at **−82.70°**, and the extended trials started at **−14.06°**. Other starting joint angles are in the comparison CSV.

| Measure | Bent | Extended |
|---|---:|---:|
| Valid responses | 900/900 | 900/900 |
| Observed rate across trials | 9.986–9.988 Hz | 9.988 Hz |
| Median SDK latency across trials | 13.036–13.107 ms | 13.042–13.086 ms |
| 95th-percentile latency across trials | 17.279–17.411 ms | 17.253–17.324 ms |
| Peak-to-peak reported variation | Up to 0.09° on J1 and J6 in trial 3 | 0.00° in all three trials |

Timing was similar across the two tested poses. These measurements establish repeatability for the Pi-side polling setup under the tested conditions. An independent wrist measurement would be needed to compare physical sag.

The 17-segment repositioning move advanced through the intermediate waypoints and timed out at the final target. J2 and J4 ended at **+0.876°** and **−0.872°** error. The extended trials used the achieved stationary pose. The repositioning failure remains part of the motion record.

Artifacts: [per-trial dataset](t01/t01-pose-comparison.csv), [pose comparison](t01/t01-pose-comparison.pdf), [repositioning log](t01/t01-extended-pose-move-20261203-153309.jsonl), [final waypoint plot](t01/t01-extended-pose-final-waypoint.pdf).

## T02 — Stop and cancellation

**Inconclusive for an active-motion stop.** A short J4 return and a three-segment J1/J3 move both reached their final settle deadlines and returned `stop_requested: true`. Neither result establishes that Ctrl+C interrupted an active movement.

For the three-segment move, the last seven reported readings were identical over about **0.390 s**. J2 was **+0.96°** from its unchanged target and J3 was **+0.65°** from target. The final waypoint failed the ±0.5° endpoint check. These numbers come from the console excerpt. The full T02 execution logs were on the Pi at handoff.

The first capture wrapper failed with a Python recursion error and was set aside. The physical attempts used the existing runner. Before testing overlapping commands, return to T02 and observe a deliberate stop while motion is still visible. Residual motion, physical stopping latency, and queue behavior remain unmeasured.

Artifacts: [single return segment](t02/t02-single-return-checked.json), [three-segment J1/J3 plan](t02/t02-j1-j3-direct-checked.json).

## T03 — Online feedback and one goal over SSH

### Read-only HTTP feedback

The laptop read the Pi’s HTTP service over an SSH tunnel with motion disabled. Over about 30 s, **226 of 227 requests** succeeded, giving about **7.5 valid responses per second**. One request timed out after **1.001 s**. Of the successful requests, 44 exceeded the 100 ms request interval.

| Measure | Median | 95th percentile | Maximum |
|---|---:|---:|---:|
| Pi SDK query duration | 14.85 ms | 15.02 ms | 15.92 ms |
| Pi-reported sample age | 69.49 ms | 127.01 ms | 129.36 ms |
| Laptop HTTP round trip for successful requests | 44.48 ms | 314.41 ms | 820.33 ms |

The Pi SDK timing was relatively steady while HTTP round-trip times varied. The recording cannot locate the delay within the HTTP and SSH path. Pi-reported sample age can be lower than the age on laptop receipt. A same-pose validation request passed with **0.000°** start error and no motion in **35.254 ms** round trip. A proposed 0.9° goal was set aside before execution because it was too small for a meaningful movement trial on this arm.

Artifacts: [raw HTTP data](t03/t03-live-feedback-20261203-161812.jsonl), [timing statistics](t03/t03-live-feedback-20261203-161812.summary.json), [timing figure](t03/t03-live-feedback-20261203-161812.pdf).

### Single checked J1 goal

The laptop launched the existing segmented Pi runner over SSH and followed its log live. The checked move requested **−3.5° on J1**, with the other targets held constant. The 31 feedback samples showed:

| Event | Time after dispatch |
|---|---:|
| SDK call returned | 12.553 ms |
| First change in reported J2 angle | 0.156 s |
| First change in reported J1 angle | 0.286 s |
| J1 first entered ±0.5° | 0.676 s |
| Waypoint settle timeout | 2.025 s |

J1 started at **−82.17°** and finished at **−85.25°**, or **+0.42°** from target. J2 started at **90.43°** and finished at **91.40°**, or **+0.97°** from its unchanged target. J2 therefore kept the all-joint settle check from passing. The ordering of the first changes refers to sampled SDK readings. Physical movement and the reason for the J2 change remain unverified.

The run demonstrated that the laptop can launch a checked goal and observe dispatch, feedback, and the terminal result live. The timestamps measure Pi-side execution. Laptop reception latency was not instrumented for this trial, and live HTTP motion was not exercised.

Artifacts: [raw motion log](t03/t03-ssh-j1-return-run01.jsonl), [joint dataset](t03/t03-ssh-j1-return-run01.csv), [timing summary](t03/t03-ssh-j1-return-run01.summary.json), [J1 and J2 figure](t03/t03-ssh-j1-return-run01.pdf).

## Next session — T04 individual joint response

Resume at **T04** with a fresh pose snapshot and a reviewed, clear path. Start with J1 and J2, command one joint at a time in each direction, and record every joint. Test whether J2’s reported shift repeats during J1 commands and use an independent physical reference where feasible. Treat small displacements around 1–2° as response-characterization conditions. Use a larger, checked displacement for an initial movement that should be observable. Keep the current thresholds while gathering evidence.

T05 onward and the visual-servoing experiments have no benchmark results yet. T02 still needs a successful active-motion interruption trial before overlapping commands are considered.
