#!/usr/bin/env python3
"""Run one explicitly authorized myArm trajectory locally on the Pi."""

import argparse
import hashlib
import json
import math
import time
from pathlib import Path

from trajectory_execution import ExecutionSettings, execute_trajectory
from trajectory_validation import (
    PUZZLE_STAGE_TOLERANCE_DEG,
    START_TOLERANCE_DEG,
    seven_numbers,
    validate_trajectory,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", type=Path)
    parser.add_argument("sdk_limits", type=Path)
    parser.add_argument("log", type=Path)
    parser.add_argument("--execute", action="store_true")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--step-and-settle", action="store_true",
                      help="Wait for measured convergence at each waypoint")
    mode.add_argument("--approach-segments", action="store_true",
                      help="Run a prechecked, segmented ring approach")
    mode.add_argument("--puzzle-stage", action="store_true",
                      help="Run one prechecked empty-board puzzle stage")
    parser.add_argument("--approach-goal-tolerance-deg", type=float, metavar="DEGREES",
                        help="Override the approach endpoint tolerance, up to the checked 2° margin")
    parser.add_argument("--plan-sha256", required=True)
    parser.add_argument("--sdk-speed", required=True, type=int, choices=range(1, 101),
                        metavar="1-100")
    args = parser.parse_args()

    if not args.execute:
        parser.error("Live execution requires --execute")
    approach_goal = args.approach_goal_tolerance_deg
    if approach_goal is not None and (
        not args.approach_segments or not (0.0 < approach_goal <= 2.0)
    ):
        parser.error("Approach goal tolerance requires --approach-segments and must be in (0, 2] degrees")


    try:
        plan_bytes = args.plan.read_bytes()
        digest = hashlib.sha256(plan_bytes).hexdigest()
        if digest != args.plan_sha256:
            raise ValueError("Plan digest differs from the reviewed file")

        document = json.loads(plan_bytes)
        version = document.get("schema_version")
        if type(version) is not int or version != 1:
            raise ValueError("Unsupported plan schema version")
        if document.get("robot_model") != "myarm_300_pi":
            raise ValueError("Unexpected robot model")
        if args.approach_segments and document.get("motion_mode") != "first_ring_approach_segments":
            raise ValueError("Approach segments require a checked segment export")
        if document.get("motion_mode") == "first_ring_approach_segments" and not args.approach_segments:
            raise ValueError("Use --approach-segments for this export")
        if args.puzzle_stage != (document.get("motion_mode") == "empty_board_puzzle_stage"):
            raise ValueError("Empty-board stage exports require --puzzle-stage")
        use_segments = args.approach_segments or args.puzzle_stage

        trajectory = document["trajectory"]
        points = trajectory["points"]
        start = seven_numbers(points[0]["positions"], "Planned start")
        limits = json.loads(args.sdk_limits.read_text(encoding="utf-8"))["MyArm"]
        lower, upper = limits["angles_min"], limits["angles_max"]
        validate_trajectory(trajectory, [math.degrees(x) for x in start], lower, upper)

        settings = ExecutionSettings(
            sdk_speed=args.sdk_speed,
            path_tolerance_deg=1.0,
            goal_tolerance_deg=(
                approach_goal if approach_goal is not None else
                PUZZLE_STAGE_TOLERANCE_DEG if args.puzzle_stage else 0.5
            ),
            max_lateness_s=0.08,
            feedback_timeout_s=0.5,
            heartbeat_timeout_s=2.0,
            goal_timeout_s=2.0,
            start_tolerance_deg=(
                PUZZLE_STAGE_TOLERANCE_DEG if args.puzzle_stage else START_TOLERANCE_DEG
            ),
        )
        with args.log.open("x", encoding="utf-8", buffering=1) as log:
            def record(event, **fields):
                log.write(json.dumps({
                    "event": event,
                    "monotonic_sec": time.monotonic(),
                    **fields,
                }, allow_nan=False) + "\n")

            record("run_requested", plan_sha256=digest,
                   point_count=len(points), settings=vars(settings),
                   step_and_settle=args.step_and_settle,
                   approach_segments=args.approach_segments, puzzle_stage=args.puzzle_stage)

            from pymycobot.myarm import MyArm

            class LoggedArm(MyArm):
                waypoint_index = 1 if args.step_and_settle or use_segments else 0

                def send_angles(self, angles, speed):
                    index = self.waypoint_index
                    record("dispatch_attempt", index=index,
                           scheduled_time=points[index]["time_from_start"],
                           target_deg=angles, sdk_speed=speed)
                    result = super().send_angles(angles, speed)
                    record("sdk_call_returned", index=index)
                    self.waypoint_index += 1
                    return result

            arm = LoggedArm("/dev/ttyAMA0", 115200)
            try:
                result = execute_trajectory(
                    arm, trajectory, lower, upper, settings,
                    cancelled=lambda: False,
                    heartbeat_age=lambda: 0.0,
                    step_and_settle=args.step_and_settle,
                    approach_segments=use_segments,
                    report_feedback=lambda elapsed, actual, desired: record(
                        "feedback", elapsed_sec=elapsed,
                        actual_deg=actual, desired_deg=desired,
                    ),
                )
                record("result", **result)
            finally:
                arm.close()

        print(json.dumps(result))
        return 0 if result["status"] == "succeeded" else 1
    except Exception as error:
        print(f"Offline hardware runner failed: {error}", flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
