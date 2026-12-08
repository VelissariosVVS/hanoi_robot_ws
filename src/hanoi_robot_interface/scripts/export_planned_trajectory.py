#!/usr/bin/env python3
"""Export one RViz MoveIt plan as a versioned JSON file."""

import argparse
import json
import time
from pathlib import Path

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosidl_runtime_py.convert import message_to_ordereddict

from trajectory_validation import JOINT_NAMES
from validate_planned_trajectory import PlanReceiver


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="Path for the new JSON file")
    parser.add_argument("--first-ring-approach", action="store_true")
    args = parser.parse_args()

    rclpy.init()
    node = (
        PlanReceiver("/first_ring_approach/plan",
                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if args.first_ring_approach else PlanReceiver()
    )

    try:
        print("Waiting for the first-ring approach." if args.first_ring_approach
              else "Waiting for a plan. Click Plan in RViz.", flush=True)
        deadline = time.monotonic() + 120.0
        while rclpy.ok() and node.plan is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)

        plan = node.plan
        if plan is None:
            raise ValueError("No plan received")
        if len(plan.trajectory) != 1:
            raise ValueError("Expected exactly one robot trajectory")

        robot_trajectory = plan.trajectory[0]
        if robot_trajectory.multi_dof_joint_trajectory.points:
            raise ValueError("Multi-DOF trajectories are unsupported")

        joint_trajectory = robot_trajectory.joint_trajectory
        if list(joint_trajectory.joint_names) != JOINT_NAMES:
            raise ValueError("Joint names or order do not match the myArm")
        if len(joint_trajectory.points) < 2:
            raise ValueError("Expected at least two trajectory points")

        document = {
            "schema_version": 1,
            "robot_model": plan.model_id or "myarm_300_pi",
            "trajectory": message_to_ordereddict(joint_trajectory),
        }
        encoded = json.dumps(document, indent=2, allow_nan=False)
        if json.loads(encoded) != document:
            raise ValueError("JSON round trip changed the plan")

        with args.output.open("x", encoding="utf-8") as output:
            output.write(encoded + "\n")

        print(f"Exported {len(joint_trajectory.points)} points to {args.output}")
        return 0
    except (ValueError, OSError) as error:
        print(f"Export failed: {error}", flush=True)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
