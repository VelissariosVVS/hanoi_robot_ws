#!/usr/bin/env python3
"""Execute all seven transfers from the validated package beside this launcher."""

from datetime import datetime
import json
from pathlib import Path
import signal
import time

from puzzle_pi import connected_arm, validated_package
from trajectory_execution import ExecutionSettings, execute_trajectory
from trajectory_validation import PUZZLE_STAGE_TOLERANCE_DEG


def run_sequence(arm, stages, lower, upper, record, cancelled, *, executor=execute_trajectory):
    tolerance = PUZZLE_STAGE_TOLERANCE_DEG
    settings = ExecutionSettings(
        sdk_speed=1, path_tolerance_deg=2.0, goal_tolerance_deg=tolerance,
        max_lateness_s=0.08, feedback_timeout_s=0.5, heartbeat_timeout_s=2.0,
        goal_timeout_s=2.0, start_tolerance_deg=tolerance,
    )
    for stage in stages:
        label = {"transfer": stage["transfer"], "stage": stage["stage"]}
        title = (f"Transfer {stage['transfer']}/7 {stage['stage']}"
                 if stage["transfer"] else "Move to initial pose")
        record("stage_start", **label)
        result = executor(
            arm, stage["trajectory"], lower, upper, settings,
            cancelled=cancelled, heartbeat_age=lambda: 0.0, approach_segments=True,
            report_feedback=lambda elapsed, actual, desired: record(
                "feedback", **label, elapsed_sec=elapsed, measured_deg=actual, desired_deg=desired,
            ),
        )
        record("stage_result", **label, **result)
        print(f"{title}: {result['status']}", flush=True)
        if result["status"] != "succeeded":
            print(result.get("error") or "Execution interrupted", flush=True)
            return 1
    print("All seven empty-board transfers completed.", flush=True)
    return 0


def main():
    folder = Path(__file__).resolve().parent
    cancelled = False

    def cancel(_signum, _frame):
        nonlocal cancelled
        cancelled = True

    signal.signal(signal.SIGINT, cancel)
    signal.signal(signal.SIGTERM, cancel)
    try:
        stages, digest, lower, upper = validated_package(folder)
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        path = folder / f"puzzle-run-{stamp}.jsonl"
        with path.open("x", encoding="utf-8", buffering=1) as log:
            def record(event, **fields):
                log.write(json.dumps(
                    {"event": event, "monotonic_sec": time.monotonic(), **fields},
                    allow_nan=False,
                ) + "\n")

            record("run_start", plan_sha256=digest)
            print(f"Log: {path}", flush=True)
            with connected_arm() as arm:
                status = run_sequence(arm, stages, lower, upper, record, lambda: cancelled)
            record("run_result", status="succeeded" if status == 0 else "failed")
            return status
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, ImportError) as error:
        print(f"Puzzle execution failed: {error}", flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
