#!/usr/bin/env python3
"""Publish myArm joint feedback over HTTP or direct SSH."""

import json
import math
import os
import select
import subprocess
import time
from urllib.error import URLError
from urllib.request import urlopen

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from sensor_msgs.msg import JointState


JOINT_NAMES = [
    "joint1_to_base",
    "joint2_to_joint1",
    "joint3_to_joint2",
    "joint4_to_joint3",
    "joint5_to_joint4",
    "joint6_to_joint5",
    "joint7_to_joint6",
]


class LaptopFeedback(Node):
    def __init__(self):
        super().__init__("myarm_feedback")

        self.url = "http://127.0.0.1:8765/joint_angles"
        self.timeout = 0.5
        self.ssh_response_timeout = 10.0
        self.connected = False
        self.failure_reported = False
        host = self.declare_parameter("ssh_host", "").value
        self.ssh = None
        self.ssh_buffer = b""
        if host:
            self.ssh = subprocess.Popen(
                ["ssh", "-T", "--", host, "python3 ~/pi_ssh_feedback.py"],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            )
            try:
                if self.read_ssh_line(60.0) != b"ready":
                    raise ValueError("Pi feedback reader did not report ready")
            except BaseException:
                self.close_ssh()
                raise

        self.publisher = self.create_publisher(
            JointState, "/joint_states", 10
        )
        self.timer = self.create_timer(0.2, self.read_feedback)

    def read_ssh_line(self, timeout):
        deadline = time.monotonic() + timeout
        while b"\n" not in self.ssh_buffer:
            remaining = max(0.0, deadline - time.monotonic())
            if not select.select([self.ssh.stdout], [], [], remaining)[0]:
                raise TimeoutError("SSH feedback response timed out")
            data = os.read(self.ssh.stdout.fileno(), 1024)
            if not data:
                raise OSError("SSH feedback reader exited")
            self.ssh_buffer += data
            if len(self.ssh_buffer) > 4096:
                raise ValueError("SSH feedback response too long")
        line, self.ssh_buffer = self.ssh_buffer.split(b"\n", 1)
        return line

    def close_ssh(self):
        if self.ssh is not None:
            process = self.ssh
            self.ssh = None
            process.terminate()
            try:
                process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            process.stdin.close()
            process.stdout.close()

    def read_feedback(self):
        request_time = self.get_clock().now()
        started = time.monotonic()

        try:
            if self.ssh is None:
                with urlopen(self.url, timeout=self.timeout) as response:
                    payload = json.load(response)
            else:
                try:
                    self.ssh.stdin.write(b"read\n")
                    self.ssh.stdin.flush()
                    payload = json.loads(self.read_ssh_line(self.ssh_response_timeout))
                except (OSError, ValueError):
                    self.timer.cancel()
                    self.close_ssh()
                    self.get_logger().error("Direct SSH session ended. Restart the feedback node to reconnect.")
                    raise

            if time.monotonic() - started > self.timeout:
                raise ValueError("Feedback response arrived too late to publish")

            if not isinstance(payload, dict):
                raise ValueError("Expected a JSON object")

            angles = payload.get("angles_deg")
            valid = (
                isinstance(angles, list)
                and len(angles) == 7
                and all(
                    type(value) in (int, float)
                    and math.isfinite(value)
                    for value in angles
                )
            )
            if not valid:
                raise ValueError("Expected seven finite joint angles")

            sample_age = payload.get("sample_age_sec")
            if not (
                type(sample_age) in (int, float)
                and math.isfinite(sample_age)
                and sample_age >= 0
            ):
                raise ValueError("Missing or invalid sample age")
            if sample_age + time.monotonic() - started > self.timeout:
                raise ValueError("Feedback sample is too old")

        except (URLError, OSError, ValueError) as exc:
            if not self.failure_reported:
                self.get_logger().warning(
                    "Feedback unavailable; publication stopped: {}".format(exc)
                )
            self.failure_reported = True
            self.connected = False
            return

        message = JointState()
        # Subtract the server's sample age from request time conservatively.
        message.header.stamp = (
            request_time - Duration(seconds=sample_age)
        ).to_msg()
        message.name = JOINT_NAMES
        message.position = [math.radians(value) for value in angles]
        self.publisher.publish(message)

        if not self.connected:
            self.get_logger().info("Receiving and publishing robot feedback")
        self.connected = True
        self.failure_reported = False


def main(args=None):
    rclpy.init(args=args)
    node = LaptopFeedback()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_ssh()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
