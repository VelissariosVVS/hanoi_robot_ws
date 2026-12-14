"""Run inside an isolated Galactic container. Write only the arm goal to stdout."""

import json
import os
import signal
import subprocess
import sys
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import DisplayTrajectory
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosidl_runtime_py.convert import message_to_ordereddict


def main():
    # Keep launch and ROS diagnostics out of the JSON stream.
    output = os.fdopen(os.dup(sys.stdout.fileno()), "w")
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    rclpy.init()
    node = rclpy.create_node("export_first_approach")
    transfer = "--transfer" in sys.argv
    plans = []
    node.create_subscription(
        DisplayTrajectory,
        "/first_transfer/plan" if transfer else "/first_ring_approach/plan",
        lambda msg: plans.append(msg),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    launch = subprocess.Popen(
        [
            "ros2",
            "launch",
            "hanoi_task_planning",
            "thor_hanoi_preview.launch.py",
            "rviz:=false",
            "plan:=true",
            "first_transfer:=true" if transfer else "approach_only:=true",
            "start_angles:=-2.02 12.21 9.40 -42.36 -4.21 -114.87 -46.66",
        ]
    )
    try:
        deadline = time.monotonic() + 240
        while not plans:
            if launch.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError("No trajectory published. Check the planner log.")
            rclpy.spin_once(node, timeout_sec=0.5)
        segments = plans[0].trajectory
        if not segments or (not transfer and len(segments) != 1):
            raise ValueError("Unexpected number of motion stages")
        goals = []
        for segment in segments:
            if (
                segment.multi_dof_joint_trajectory.points
                or not segment.joint_trajectory.points
            ):
                raise ValueError("Expected fixed-base joint trajectories")
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = segment.joint_trajectory
            goals.append(message_to_ordereddict(goal.trajectory))
        json.dump(goals if transfer else goals[0], output, allow_nan=False)
        output.close()
    finally:
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            launch.wait(timeout=20)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
