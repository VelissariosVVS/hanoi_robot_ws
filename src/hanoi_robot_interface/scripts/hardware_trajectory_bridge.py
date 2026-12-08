#!/usr/bin/env python3
"""Expose the Pi trajectory executor as a ROS FollowJointTrajectory action."""

import json
import math
import threading
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from rosidl_runtime_py.convert import message_to_ordereddict

from trajectory_validation import JOINT_NAMES, seven_numbers


class HardwareTrajectoryBridge(Node):
    def __init__(self):
        super().__init__("myarm_trajectory_bridge")
        self.declare_parameter("service_url", "http://127.0.0.1:8765")
        self.declare_parameter("request_timeout", 0.5)
        self.declare_parameter("poll_period", 0.2)
        self.service_url = self.get_parameter("service_url").value.rstrip("/")
        self.request_timeout = self.get_parameter("request_timeout").value
        self.poll_period = self.get_parameter("poll_period").value
        if not all(
            type(value) in (int, float) and math.isfinite(value) and value > 0
            for value in (self.request_timeout, self.poll_period)
        ):
            raise ValueError("HTTP timeout and polling period must be positive")
        self._lock = threading.Lock()
        self._busy = False
        self._settings = None
        self.action_server = ActionServer(
            self, FollowJointTrajectory,
            "/arm_controller/follow_joint_trajectory",
            execute_callback=self.execute,
            goal_callback=self.accept_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )

    def request(self, path, body=None):
        request = Request(
            self.service_url + path,
            data=None if body is None else json.dumps(body, allow_nan=False).encode(),
            headers={} if body is None else {"Content-Type": "application/json"},
            method="GET" if body is None else "POST",
        )
        with urlopen(request, timeout=self.request_timeout) as response:
            result = json.load(response)
        if not isinstance(result, dict):
            raise ValueError("Pi response must be a JSON object")
        return result

    def accept_goal(self, goal):
        with self._lock:
            if self._busy:
                return GoalResponse.REJECT
            self._busy = True
        try:
            status = self.request("/execution_status")
            if status.get("state") not in ("idle", "succeeded", "failed"):
                raise ValueError("Pi is already executing or unavailable")
            if status.get("motion_enabled") is not True:
                raise ValueError("Pi service has motion disabled")
            settings = status.get("execution_settings")
            if not isinstance(settings, dict):
                raise ValueError("Pi execution settings are unavailable")
            for name in ("path_tolerance_deg", "goal_tolerance_deg", "goal_timeout_s"):
                value = settings.get(name)
                if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                    raise ValueError("Pi returned invalid execution settings")
            self.check_goal(goal, settings)
            self._settings = settings
            return GoalResponse.ACCEPT
        except Exception as exc:
            self.get_logger().warning("Trajectory rejected: {}".format(exc))
            with self._lock:
                self._busy = False
            return GoalResponse.REJECT

    @staticmethod
    def check_goal(goal, settings):
        if list(goal.trajectory.joint_names) != JOINT_NAMES:
            raise ValueError("Joint names and order must match the arm")
        if len(goal.trajectory.points) < 2:
            raise ValueError("At least two trajectory points are required")
        for point in goal.trajectory.points:
            seven_numbers(list(point.positions), "Trajectory positions")
        if goal.multi_dof_trajectory.points:
            raise ValueError("Multi-DOF trajectories are unsupported")
        if goal.component_path_tolerance or goal.component_goal_tolerance:
            raise ValueError("Component tolerances are unsupported")
        stamp = goal.trajectory.header.stamp
        if stamp.sec != 0 or stamp.nanosec != 0:
            raise ValueError("Scheduled trajectory starts are unsupported")
        for tolerances, setting in (
            (goal.path_tolerance, "path_tolerance_deg"),
            (goal.goal_tolerance, "goal_tolerance_deg"),
        ):
            names = set()
            for tolerance in tolerances:
                if tolerance.name not in JOINT_NAMES or tolerance.name in names:
                    raise ValueError("Unknown or duplicate tolerance joint")
                names.add(tolerance.name)
                if tolerance.velocity != 0 or tolerance.acceleration != 0:
                    raise ValueError("Velocity/acceleration tolerances are unsupported")
                position = tolerance.position
                if not math.isfinite(position) or position < 0:
                    raise ValueError("Disabling tolerances is unsupported")
                if position > 0 and position + 1e-9 < math.radians(settings[setting]):
                    raise ValueError("Requested tolerance is tighter than Pi settings")
        goal_time = goal.goal_time_tolerance
        if goal_time.sec < 0 or not 0 <= goal_time.nanosec < 1_000_000_000:
            raise ValueError("Invalid goal time tolerance")
        seconds = goal_time.sec + goal_time.nanosec / 1e9
        if seconds > 0 and seconds + 1e-9 < settings["goal_timeout_s"]:
            raise ValueError("Requested goal deadline is tighter than Pi settings")

    def publish_feedback(self, handle, status, request_started):
        data = status.get("feedback")
        if data is None:
            return
        age = data.get("sample_age_sec")
        if type(age) not in (int, float) or not math.isfinite(age) or age < 0:
            raise RuntimeError("Pi returned invalid feedback age")
        if age + time.monotonic() - request_started > 0.5:
            raise RuntimeError("Execution feedback is stale")
        actual = seven_numbers(data.get("measured_angles_deg"), "Actual angles")
        desired = seven_numbers(data.get("desired_angles_deg"), "Desired angles")
        message = FollowJointTrajectory.Feedback()
        message.header.stamp = (
            self.get_clock().now()
            - Duration(seconds=age + time.monotonic() - request_started)
        ).to_msg()
        message.joint_names = JOINT_NAMES
        message.actual.positions = [math.radians(v) for v in actual]
        message.desired.positions = [math.radians(v) for v in desired]
        message.error.positions = [
            desired - actual
            for desired, actual in zip(message.desired.positions, message.actual.positions)
        ]
        handle.publish_feedback(message)

    def execute(self, handle):
        result = FollowJointTrajectory.Result()
        execution_id = None
        cancel_sent = False
        try:
            if handle.is_cancel_requested:
                handle.canceled()
                result.error_string = "Cancelled before submission"
                return result
            payload = message_to_ordereddict(handle.request.trajectory)
            # Submit ONCE. An uncertain response must never trigger a retry.
            reply = self.request("/execute_trajectory", payload)
            execution_id = reply.get("execution_id")
            if reply.get("execution_requested") is not True or not isinstance(execution_id, str) or not execution_id:
                raise RuntimeError("Pi execution acceptance is unknown")
            last_point = handle.request.trajectory.points[-1]
            duration = last_point.time_from_start.sec + last_point.time_from_start.nanosec / 1e9
            deadline = time.monotonic() + duration + self._settings["goal_timeout_s"] + 5.0
            while rclpy.ok():
                if handle.is_cancel_requested and not cancel_sent:
                    try:
                        self.request("/cancel", {"execution_id": execution_id})
                    except HTTPError as exc:
                        if exc.code != 409:
                            raise
                    cancel_sent = True
                requested = time.monotonic()
                status = self.request("/execution_status")
                if status.get("execution_id") != execution_id:
                    raise RuntimeError("Pi execution identifier changed")
                state = status.get("state")
                if state == "succeeded":
                    terminal = status.get("result", {})
                    measured = seven_numbers(terminal.get("measured_angles_deg"), "Final angles")
                    error = max(
                        abs(actual - math.degrees(target))
                        for actual, target in zip(measured, last_point.positions)
                    )
                    if terminal.get("status") != "succeeded" or error > self._settings["goal_tolerance_deg"]:
                        raise RuntimeError("Pi success does not confirm the requested endpoint")
                    handle.succeed()
                    result.error_code = result.SUCCESSFUL
                    return result
                if state == "failed":
                    terminal = status.get("result", {})
                    error = str(terminal.get("error", "Pi execution failed"))
                    if "stop_error" in terminal:
                        error += "; stop request failed: " + str(terminal["stop_error"])
                    result.error_string = error
                    if cancel_sent and "cancelled" in error.lower() and "stop_error" not in terminal:
                        handle.canceled()
                    else:
                        handle.abort()
                        result.error_code = (
                            result.GOAL_TOLERANCE_VIOLATED
                            if "Final position" in error
                            else result.PATH_TOLERANCE_VIOLATED
                        )
                    return result
                if state not in ("queued", "running"):
                    raise RuntimeError("Unexpected Pi execution state")
                self.publish_feedback(handle, status, requested)
                if time.monotonic() > deadline:
                    raise RuntimeError("Pi execution completion deadline exceeded")
                try:
                    heartbeat = self.request("/heartbeat", {"execution_id": execution_id})
                    if heartbeat.get("accepted") is not True:
                        raise RuntimeError("Pi rejected execution heartbeat")
                except HTTPError as exc:
                    if exc.code == 409:
                        continue  # May have finished between status and heartbeat.
                    raise
                time.sleep(self.poll_period)
            raise RuntimeError("ROS shutdown during execution")
        except Exception as exc:
            stop_note = "Submission may be uncertain; no execution retry was sent"
            if execution_id is not None:
                try:
                    cancellation = self.request("/cancel", {"execution_id": execution_id})
                    stop_note = "Cancellation requested" if cancellation.get("accepted") else "Cancellation not confirmed"
                except Exception:
                    stop_note = "Cancellation not confirmed; Pi heartbeat expiry is the fallback"
            self.get_logger().error("Execution failed: {}. {}".format(exc, stop_note))
            handle.abort()
            result.error_code = result.PATH_TOLERANCE_VIOLATED
            result.error_string = "{}. {}".format(exc, stop_note)
            return result
        finally:
            with self._lock:
                self._busy = False


def main(args=None):
    rclpy.init(args=args)
    node = HardwareTrajectoryBridge()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.action_server.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
