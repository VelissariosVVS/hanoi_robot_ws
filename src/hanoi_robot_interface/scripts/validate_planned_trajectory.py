#!/usr/bin/env python3
"""Send a newly published MoveIt plan to the Pi for validation only."""

import json
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

import rclpy
from rclpy.node import Node
from moveit_msgs.msg import DisplayTrajectory
from rosidl_runtime_py.convert import message_to_ordereddict


class PlanReceiver(Node):
    def __init__(self, topic="/display_planned_path", qos=10):
        super().__init__("validate_planned_trajectory")
        self.plan = None
        self.subscription = self.create_subscription(
            DisplayTrajectory,
            topic,
            self.receive_plan,
            qos,
        )

    def receive_plan(self, message):
        if self.plan is None:
            self.plan = message


def main():
    rclpy.init()
    node = PlanReceiver()

    try:
        print("Waiting for a NEW plan. Click Plan in RViz.", flush=True)

        deadline = time.monotonic() + 120.0
        while rclpy.ok() and node.plan is None:
            if time.monotonic() >= deadline:
                raise RuntimeError("No new plan received within 120 seconds")
            rclpy.spin_once(node, timeout_sec=0.2)

        if node.plan is None:
            raise RuntimeError("Stopped before receiving a plan")

        if len(node.plan.trajectory) != 1:
            raise ValueError("Expected exactly one robot trajectory")

        robot_trajectory = node.plan.trajectory[0]
        if robot_trajectory.multi_dof_joint_trajectory.points:
            raise ValueError("Multi-DOF trajectories are unsupported")

        trajectory = robot_trajectory.joint_trajectory
        payload = message_to_ordereddict(trajectory)
        body = json.dumps(payload, allow_nan=False).encode("utf-8")

        print(
            "Sending {} points for validation only.".format(
                len(trajectory.points)
            ),
            flush=True,
        )

        request = Request(
            "http://127.0.0.1:8765/validate_trajectory",
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )

        try:
            with urlopen(request, timeout=3.0) as response:
                result = json.load(response)
        except HTTPError as exc:
            print("Pi rejected request: HTTP {}".format(exc.code))
            print(exc.read().decode("utf-8", errors="replace"))
            raise SystemExit(1)

        print(json.dumps(result, indent=2))
        if (
            result.get("accepted") is not True
            or result.get("validation_only") is not True
            or result.get("motion_requested") is not False
        ):
            raise RuntimeError("Unexpected validation response")

    except (RuntimeError, ValueError, URLError, OSError) as exc:
        print("Validation failed: {}".format(exc), flush=True)
        raise SystemExit(1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
