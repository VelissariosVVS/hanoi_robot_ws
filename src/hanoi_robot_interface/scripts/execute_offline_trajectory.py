#!/usr/bin/env python3
"""Test a saved myArm trajectory with simulated feedback and a virtual clock."""

import argparse
import json
import math
from pathlib import Path

from trajectory_execution import ExecutionSettings, execute_trajectory
from trajectory_validation import seven_numbers, validate_trajectory


def simulate(trajectory, lower, upper):
    first = seven_numbers(trajectory["points"][0]["positions"], "Planned start")
    angles = [math.degrees(value) for value in first]
    validate_trajectory(trajectory, angles, lower, upper)
    elapsed = 0.0
    commands = []

    def advance(seconds):
        nonlocal elapsed
        elapsed += seconds

    class SimulatedArm:
        def get_angles(self):
            return angles.copy()

        def is_all_servo_enable(self):
            return 1

        def get_fresh_mode(self):
            return 1

        def send_angles(self, target, speed):
            angles[:] = target
            commands.append({"time_sec": elapsed, "target_deg": target.copy()})

        def stop(self):
            pass

    result = execute_trajectory(
        SimulatedArm(),
        trajectory,
        lower,
        upper,
        # Simulation settings. The fake arm applies each target immediately.
        ExecutionSettings(5, 1.0, 0.5, 0.08, 0.5, 2.0, 2.0),
        cancelled=lambda: False,
        heartbeat_age=lambda: 0.0,
        report_feedback=lambda *_: None,
        clock=lambda: elapsed,
        sleep=advance,
    )
    return {"simulation": True, "commands": commands, "result": result}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", type=Path)
    parser.add_argument("sdk_limits", type=Path)
    parser.add_argument("log", type=Path)
    args = parser.parse_args()

    try:
        document = json.loads(args.plan.read_text(encoding="utf-8"))
        if not isinstance(document, dict):
            raise ValueError("Expected a JSON plan object")
        version = document.get("schema_version")
        if type(version) is not int or version != 1:
            raise ValueError("Unsupported plan schema version")

        limits = json.loads(args.sdk_limits.read_text(encoding="utf-8"))["MyArm"]
        record = simulate(
            document["trajectory"], limits["angles_min"], limits["angles_max"]
        )
        with args.log.open("x", encoding="utf-8") as output:
            json.dump(record, output, indent=2, allow_nan=False)
            output.write("\n")

        status = record["result"]["status"]
        print(f"Simulation {status}. Logged {len(record['commands'])} commands.")
        return 0 if status == "succeeded" else 1
    except (OSError, ValueError, KeyError, IndexError, TypeError) as error:
        print(f"Offline simulation failed: {error}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
