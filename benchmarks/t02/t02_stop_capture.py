"""Record stop timing and post-stop feedback around the deployed Pi runner."""

import argparse
import json
import sys
import time
from pathlib import Path

import run_offline_hardware


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stop_log", type=Path)
    parser.add_argument("runner_args", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    execute = run_offline_hardware.execute_trajectory

    with args.stop_log.open("x", encoding="utf-8", buffering=1) as log:
        def record(event, timestamp, **fields):
            log.write(json.dumps({
                "event": event, "monotonic_sec": timestamp, **fields
            }, allow_nan=False) + "\n")

        def execute_with_stop_capture(arm, *arguments, **options):
            original_stop = arm.stop

            def capture_stop():
                requested = time.monotonic()
                try:
                    result = original_stop()
                except Exception as error:
                    record("stop_call_started", requested)
                    record("stop_call_error", time.monotonic(), error=repr(error))
                    raise

                returned = time.monotonic()
                record("stop_call_started", requested)
                record("stop_call_returned", returned, sdk_result=repr(result))
                print("Stop call returned. Recording feedback for 2 seconds.", flush=True)
                while time.monotonic() - returned < 2:
                    before = time.monotonic()
                    try:
                        angles = arm.get_angles()
                        record("post_stop_feedback", time.monotonic(),
                               request_monotonic_sec=before, angles_deg=angles)
                    except Exception as error:
                        record("post_stop_feedback_error", time.monotonic(),
                               request_monotonic_sec=before, error=repr(error))
                    time.sleep(max(0.0, before + 0.1 - time.monotonic()))
                return result

            arm.stop = capture_stop
            try:
                return execute(arm, *arguments, **options)
            finally:
                arm.stop = original_stop

        run_offline_hardware.execute_trajectory = execute_with_stop_capture
        sys.argv = ["run_offline_hardware.py", *args.runner_args]
        try:
            return run_offline_hardware.main()
        finally:
            run_offline_hardware.execute_trajectory = execute


if __name__ == "__main__":
    sys.exit(main())
