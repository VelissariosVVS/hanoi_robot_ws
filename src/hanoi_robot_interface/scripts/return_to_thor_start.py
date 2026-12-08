#!/usr/bin/env python3
"""Read the Pi, plan a checked Thor return, and optionally execute it."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shlex
import signal
import subprocess
import tempfile
import time

from trajectory_validation import seven_numbers


SCRIPTS = Path(__file__).resolve().parent
ALREADY_AT_START = "Measured start is already at thor_start"
READ_JOINTS = """printf 'read\\n' | python3 ~/pi_ssh_feedback.py"""


def select_waypoints(plan):
    """Keep the original endpoints and stay below the runner's 5° limit."""
    points = json.loads(plan.read_text())["trajectory"]["points"]
    indices = [0]
    for index in range(1, len(points)):
        start = points[indices[-1]]["positions"]
        end = points[index]["positions"]
        if max(abs(a - b) for a, b in zip(start, end)) > math.radians(4):
            last_safe = index - 1
            if last_safe == indices[-1]:
                raise ValueError("Source waypoints are too far apart")
            indices.append(last_safe)
    if indices[-1] != len(points) - 1:
        indices.append(len(points) - 1)
    return [str(index) for index in indices]


def prepare_return(args, angles, directory):
    full_plan = directory / "return-full.json"
    checked_plan = directory / f"thor-return-{directory.name}.json"
    launch_log = directory / "launch.log"
    env = os.environ | {
        "ROS_DOMAIN_ID": str(args.domain),
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
    }
    launch_args = [
        "ros2", "launch", "hanoi_task_planning", "thor_hanoi_preview.launch.py",
        "home_only:=true", "robot_platform_height:=0.077", "rviz:=false",
        "board_removed:=" + str(args.board_removed).lower(),
        f"home_retreat:={args.lift}",
        "start_angles:=" + " ".join(map(str, angles)),
    ]
    with launch_log.open("w") as log:
        launch = subprocess.Popen(
            launch_args, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True,
        )
        try:
            deadline = time.monotonic() + 70
            while time.monotonic() < deadline:
                status = launch_log.read_text()
                if ALREADY_AT_START in status:
                    return None
                if "Return home planned for preview." in status:
                    break
                if launch.poll() is not None or any(
                    message in status for message in (
                        "No solution found.", "The Hanoi scene did not load.",
                        "Measured starting pose is outside bounds or in collision",
                        "Named initial pose is outside bounds or in collision",
                    )
                ):
                    raise RuntimeError(f"No return path was planned. See {launch_log}")
                time.sleep(0.25)
            else:
                raise RuntimeError(f"Return planning timed out. See {launch_log}")

            subprocess.run(
                ["python3", SCRIPTS / "export_planned_trajectory.py",
                 "--first-ring-approach", full_plan],
                check=True, env=env, timeout=15,
            )
            subprocess.run(
                ["python3", SCRIPTS / "prepare_approach_segments.py",
                 full_plan, checked_plan, *select_waypoints(full_plan)],
                check=True, env=env,
            )
            return checked_plan
        finally:
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
                try:
                    launch.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGTERM)
                    launch.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pi", default="er@192.168.0.3")
    parser.add_argument("--domain", type=int, default=137, help="Dedicated local ROS domain")
    parser.add_argument("--lift", type=float, default=0.0, help="Initial vertical retreat in metres")
    parser.add_argument("--board-removed", action="store_true",
                        help="Use only after the table, pegs and rings are physically clear")
    parser.add_argument("--execute", action="store_true",
                        help="Copy, validate and move the physical arm while you supervise")
    args = parser.parse_args()
    if not math.isfinite(args.lift) or args.lift < 0:
        parser.error("--lift must be finite and nonnegative")
    if not 0 <= args.domain <= 232:
        parser.error("--domain must be between 0 and 232")

    directory = Path(tempfile.mkdtemp(prefix="myarm-home-"))
    ssh_options = [
        "-o", "ConnectTimeout=5", "-o", "ControlMaster=auto",
        "-o", "ControlPersist=60", "-o", f"ControlPath={directory / 'ssh'}",
    ]
    try:
        reading = subprocess.check_output(
            ["ssh", *ssh_options, args.pi, READ_JOINTS],
            text=True,
        ).splitlines()
        if len(reading) != 2 or reading[0] != "ready":
            raise RuntimeError("The Pi feedback reader did not return a joint snapshot")
        angles = seven_numbers(json.loads(reading[1])["angles_deg"], "Measured start")
        print(f"Measured start (degrees): {angles}", flush=True)
        plan = prepare_return(args, angles, directory)
        if plan is None:
            print("The measured pose is already at thor_start.")
            return 0
        checksum = hashlib.sha256(plan.read_bytes()).hexdigest()
        print(f"Checked return: {plan} (SHA-256 {checksum})", flush=True)
        if not args.execute:
            return 0

        subprocess.run(["scp", *ssh_options, plan, f"{args.pi}:~/"], check=True)
        limits_code = (
            'import pymycobot; from pathlib import Path; '
            'print(Path(pymycobot.__file__).with_name("robot_limit.json"))'
        )
        remote_command = (
            f"limits=$(python3 -c {shlex.quote(limits_code)}) && "
            f'plan="$HOME/{plan.name}" && '
            'python3 ~/validate_offline_trajectory.py "$plan" "$limits" --check-measured-start && { '
            'python3 ~/run_offline_hardware.py "$plan" "$limits" '
            f'"$HOME/{plan.stem}.jsonl" --plan-sha256 {checksum} '
            "--sdk-speed 1 --approach-segments --execute; "
            'status=$?; printf "\\nFinal joint reading:\\n"; '
            f'{READ_JOINTS}; exit "$status"; }}'
        )
        return subprocess.run(["ssh", "-t", *ssh_options, args.pi, remote_command]).returncode
    except (OSError, KeyError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        parser.exit(1, f"Return stopped: {error}\n")
    finally:
        if (directory / "ssh").exists():
            subprocess.run(
                ["ssh", *ssh_options, "-O", "exit", args.pi],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False,
            )


if __name__ == "__main__":
    raise SystemExit(main())
