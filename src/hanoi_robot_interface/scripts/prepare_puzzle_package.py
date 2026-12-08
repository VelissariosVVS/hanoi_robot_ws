#!/usr/bin/env python3
"""Select and check all seven transfers, then build the Pi execution package."""

import argparse
import hashlib
import json
from pathlib import Path
from shutil import copy2
from types import SimpleNamespace

import rclpy
from moveit_msgs.srv import GetStateValidity

from prepare_approach_segments import segment_samples
from preview_puzzle_segments import select_indices
from puzzle_moveit import call, scene_digest, service
from puzzle_plan import ordered_stages, stage_trajectory, write_json
from trajectory_validation import JOINT_NAMES

PI_SCRIPTS = ("execute_puzzle.py", "validate_puzzle.py", "puzzle_plan.py",
              "puzzle_pi.py", "trajectory_execution.py", "trajectory_validation.py")


def prepare(document, check):
    stages = []
    for stage in ordered_stages(document, "empty_board_mtc"):
        trajectory = stage["trajectory"]
        points = [SimpleNamespace(positions=p["positions"]) for p in trajectory["points"]]
        indices = select_indices(points)
        targets = [points[i].positions for i in indices]
        label = f"Transfer {stage['transfer']} {stage['stage']}"
        for segment, (start, target) in enumerate(zip(targets, targets[1:]), 1):
            for pose in segment_samples(start, target):
                result = check(list(pose))
                if not result.valid:
                    contacts = ", ".join(sorted({
                        f"{c.contact_body_1} / {c.contact_body_2}" for c in result.contacts
                    }))
                    raise ValueError(f"{label}, segment {segment} rejected ({contacts or 'invalid state'})")
        stages.append({**stage, "source_indices": indices,
                       "trajectory": stage_trajectory(trajectory, targets)})
        print(f"{label}: {len(indices)-1} moves checked", flush=True)
    return {**document, "kind": "empty_board_segments", "stages": stages}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Full-resolution MTC export")
    parser.add_argument("package", type=Path, help="New Pi package directory")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("prepare_puzzle_package")
    try:
        if args.package.exists():
            raise ValueError("Choose a new package directory")
        source = args.source.read_bytes()
        document = json.loads(source)
        if scene_digest(node) != document["scene_sha256"]:
            raise ValueError("MoveIt scene differs from the saved plan's scene")
        client = service(node, GetStateValidity, "/check_state_validity")
        request = GetStateValidity.Request()
        request.group_name = "arm"
        request.robot_state.is_diff = True
        request.robot_state.joint_state.name = JOINT_NAMES

        def check(positions):
            request.robot_state.joint_state.position = positions
            return call(node, client, request)

        package = prepare(document, check)
        if scene_digest(node) != document["scene_sha256"]:
            raise ValueError("MoveIt scene changed during collision checks")
        package["source_sha256"] = hashlib.sha256(source).hexdigest()
        args.package.mkdir()
        for name in PI_SCRIPTS:
            copy2(Path(__file__).with_name(name), args.package / name)
        digest = write_json(args.package / "puzzle.json", package)
        # Publish the checksum last so a partial package cannot be launched.
        (args.package / "puzzle.sha256").write_text(digest + "\n", encoding="ascii")
        print(f"Prepared {args.package} with SHA-256 {digest}")
        return 0
    except (KeyError, OSError, RuntimeError, ValueError) as error:
        print(f"Puzzle preparation failed: {error}")
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
