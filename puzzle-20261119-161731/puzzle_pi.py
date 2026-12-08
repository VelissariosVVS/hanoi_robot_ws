"""Pi helpers shared by the read-only validator and the execution launcher."""

import fcntl
import json
import math
from contextlib import contextmanager
from pathlib import Path

from puzzle_plan import load_package
from trajectory_validation import PUZZLE_STAGE_TOLERANCE_DEG, seven_numbers


@contextmanager
def connected_arm():
    from pymycobot.myarm import MyArm

    with Path("/tmp/myarm-ttyAMA0.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        arm = MyArm("/dev/ttyAMA0", 115200)
        try:
            yield arm
        finally:
            arm.close()


def validated_package(folder):
    import pymycobot

    path = Path(pymycobot.__file__).with_name("robot_limit.json")
    limits = json.loads(path.read_text(encoding="utf-8"))["MyArm"]
    lower, upper = limits["angles_min"], limits["angles_max"]
    stages, digest = load_package(folder, lower, upper)
    return stages, digest, lower, upper


def check_start(arm, first_stage):
    desired = first_stage["trajectory"]["points"][0]["positions"]
    measured = seven_numbers(arm.get_angles(), "Measured angles")
    error = max(abs(math.degrees(a) - b) for a, b in zip(desired, measured))
    print(f"Measured start error {error:.3f}° (limit {PUZZLE_STAGE_TOLERANCE_DEG:.3f}°)")
    if error > PUZZLE_STAGE_TOLERANCE_DEG:
        raise ValueError("Measured start differs from the plan. Replan from the current pose.")
