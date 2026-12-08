"""File format and offline validation for a seven-transfer myArm package."""

import hashlib
import json
import math

from trajectory_validation import JOINT_NAMES, MAX_VELOCITY, seven_numbers, validate_trajectory

STAGES = ("approach", "descend", "lift", "carry", "lower", "retreat")
ORDER = [(transfer, stage) for transfer in range(1, 8) for stage in STAGES]
INITIAL_STAGE = (0, "initial_pose")
MODEL = "myarm_300_pi"
MAX_STEP_DEG = 5.0
HANDOFF_RAD = 1e-4


def stage_order(count, initial_pose=""):
    if count == len(ORDER):
        return ORDER
    if count == len(ORDER) + 1 and initial_pose:
        return [INITIAL_STAGE, *ORDER]
    raise ValueError("Expected seven transfers and, if needed, one named initial move")


def write_json(path, document):
    content = (json.dumps(document, indent=2, allow_nan=False) + "\n").encode()
    with path.open("xb") as stream:
        stream.write(content)
    return hashlib.sha256(content).hexdigest()


def ordered_stages(document, kind):
    if (type(document.get("schema_version")) is not int
            or document["schema_version"] != 1
            or document.get("kind") != kind or document.get("robot_model") != MODEL):
        raise ValueError(f"Expected a version 1 myArm {kind} file")
    stages = document["stages"]
    initial_pose = document.get("initial_pose", "")
    if not isinstance(initial_pose, str):
        raise ValueError("Invalid named initial pose")
    order = stage_order(len(stages), initial_pose)
    if [(stage["transfer"], stage["stage"]) for stage in stages] != order:
        raise ValueError("Unexpected puzzle stage order")
    clearance = document["peg_clearance_m"]
    if type(clearance) not in (float, int) or not math.isfinite(clearance) or clearance < 0:
        raise ValueError("Invalid peg clearance")
    previous = seven_numbers(document["start_positions_rad"], "Plan start")
    for stage in stages:
        trajectory = stage["trajectory"]
        if trajectory["joint_names"] != JOINT_NAMES or len(trajectory["points"]) < 2:
            raise ValueError("Expected seven myArm joints and at least two points per stage")
        positions = [seven_numbers(p["positions"], "Waypoint") for p in trajectory["points"]]
        if max(abs(a - b) for a, b in zip(previous, positions[0])) > HANDOFF_RAD:
            raise ValueError(f"Discontinuous start at transfer {stage['transfer']} {stage['stage']}")
        previous = positions[-1]
    return stages


def stage_trajectory(trajectory, selected):
    """Preserve joint targets and encode durations for the shared validator."""
    points = []
    elapsed_ns = 0
    for position in selected:
        if points:
            distance = max(abs(a - b) for a, b in zip(points[-1]["positions"], position))
            if math.degrees(distance) > MAX_STEP_DEG:
                raise ValueError("Waypoint spacing exceeds 5°")
            elapsed_ns += max(1, math.ceil(distance / MAX_VELOCITY * 1e9))
        sec, nanosec = divmod(elapsed_ns, 10**9)
        points.append({"positions": position, "time_from_start": {"sec": sec, "nanosec": nanosec}})
    return {**trajectory, "points": points}


def load_package(folder, lower, upper):
    path = folder / "puzzle.json"
    content = path.read_bytes()
    actual = hashlib.sha256(content).hexdigest()
    if actual != (folder / "puzzle.sha256").read_text(encoding="ascii").strip():
        raise ValueError("Puzzle package checksum differs from the reviewed file")
    document = json.loads(content)
    stages = ordered_stages(document, "empty_board_segments")
    for stage in stages:
        trajectory = stage["trajectory"]
        positions = [point["positions"] for point in trajectory["points"]]
        if any(max(abs(math.degrees(b-a)) for a, b in zip(previous, target)) > MAX_STEP_DEG
               for previous, target in zip(positions, positions[1:])):
            raise ValueError("Waypoint spacing exceeds 5°")
        validate_trajectory(trajectory, list(map(math.degrees, positions[0])), lower, upper)
    return stages, actual
