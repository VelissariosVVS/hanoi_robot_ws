#!/usr/bin/env python3
"""Validate a myArm trajectory file and optionally compare live joint angles."""

import argparse
import json
import math
from pathlib import Path

from trajectory_validation import (
    PUZZLE_STAGE_TOLERANCE_DEG,
    START_TOLERANCE_DEG,
    seven_numbers,
    validate_trajectory,
)


def read_measured_angles():
    from pymycobot.myarm import MyArm

    robot = MyArm("/dev/ttyAMA0", 115200)
    try:
        return seven_numbers(robot.get_angles(), "Measured joint angles")
    finally:
        robot.close()


def format_angles(angles):
    return ", ".join("{:.3f}".format(value) for value in angles)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", type=Path)
    parser.add_argument("sdk_limits", type=Path)
    parser.add_argument(
        "--check-measured-start", action="store_true",
        help="Read joint angles from the Pi serial port and check the planned start",
    )
    args = parser.parse_args()

    try:
        document = json.loads(args.plan.read_text(encoding="utf-8"))
        if not isinstance(document, dict):
            raise ValueError("Expected a JSON plan object")
        version = document.get("schema_version")
        if type(version) is not int or version != 1:
            raise ValueError("Unsupported plan schema version")

        model = document.get("robot_model")
        if not isinstance(model, str) or not model.strip():
            raise ValueError("Missing robot model reference")

        trajectory = document["trajectory"]
        start_tolerance_deg = (
            PUZZLE_STAGE_TOLERANCE_DEG
            if document.get("motion_mode") == "empty_board_puzzle_stage"
            else START_TOLERANCE_DEG
        )
        points = trajectory["points"]
        if not isinstance(points, list) or len(points) < 2:
            raise ValueError("Expected at least two trajectory points")

        limits = json.loads(args.sdk_limits.read_text(encoding="utf-8"))["MyArm"]
        start = seven_numbers(points[0]["positions"], "Planned start positions")
        start_deg = [math.degrees(position) for position in start]

        # The file-only check uses the planned start in place of a measurement.
        result = validate_trajectory(
            trajectory, start_deg, limits["angles_min"], limits["angles_max"]
        )
        end_deg = [math.degrees(position) for position in points[-1]["positions"]]
    except (OSError, ValueError, KeyError, TypeError) as error:
        print("Offline validation failed: {}".format(error))
        return 1

    print("Validated {} points over {:.3f} seconds.".format(
        result["point_count"], result["duration_sec"]
    ))
    print("Joint order: {}".format(", ".join(trajectory["joint_names"])))
    print("Planned start (deg): {}".format(format_angles(start_deg)))
    print("Planned end (deg): {}".format(format_angles(end_deg)))
    if not args.check_measured_start:
        print("Measured start check: pending. Motion requested: no.")
        return 0

    try:
        measured_deg = read_measured_angles()
    except Exception as error:
        print("Measured start check failed: {}".format(error))
        return 1

    differences = [actual - planned for actual, planned in zip(measured_deg, start_deg)]
    max_error = max(abs(difference) for difference in differences)
    print("Measured start (deg): {}".format(format_angles(measured_deg)))
    print("Measured minus planned (deg): {}".format(format_angles(differences)))
    print("Motion requested: no.")
    if max_error > start_tolerance_deg:
        print("Measured start check: mismatch ({:.3f} deg; limit {:.3f} deg).".format(
            max_error, start_tolerance_deg
        ))
        return 1

    print("Measured start check: passed ({:.3f} deg; limit {:.3f} deg).".format(
        max_error, start_tolerance_deg
    ))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
