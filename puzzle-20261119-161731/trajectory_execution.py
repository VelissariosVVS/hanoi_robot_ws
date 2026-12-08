"""Execute a validated trajectory through the myArm SDK."""

import math
import time
from collections import deque
from dataclasses import dataclass

from trajectory_validation import START_TOLERANCE_DEG, seven_numbers, validate_trajectory


@dataclass(frozen=True)
class ExecutionSettings:
    sdk_speed: int
    path_tolerance_deg: float
    goal_tolerance_deg: float
    max_lateness_s: float
    feedback_timeout_s: float
    heartbeat_timeout_s: float
    goal_timeout_s: float
    start_tolerance_deg: float = START_TOLERANCE_DEG


def execute_trajectory(
    robot,
    trajectory,
    lower_deg,
    upper_deg,
    settings,
    cancelled,
    heartbeat_age,
    report_feedback,
    clock=time.monotonic,
    sleep=time.sleep,
    *,
    step_and_settle=False,
    approach_segments=False,
):
    """Run with exclusive serial ownership; return a terminal result."""

    motion_requested = False

    def guard():
        if cancelled():
            raise RuntimeError("Execution cancelled")
        age = heartbeat_age()
        if not math.isfinite(age) or age < 0:
            raise RuntimeError("Invalid heartbeat age")
        if age > settings.heartbeat_timeout_s:
            raise RuntimeError("Laptop heartbeat expired")

    def measure():
        guard()
        before = clock()
        measured = seven_numbers(robot.get_angles(), "Joint feedback")
        if clock() - before > settings.feedback_timeout_s:
            raise RuntimeError("Joint feedback query exceeded deadline")
        guard()
        return measured

    try:
        if type(settings.sdk_speed) is not int:
            raise ValueError("SDK speed must be an integer")
        if not 1 <= settings.sdk_speed <= 100:
            raise ValueError("SDK speed must be between 1 and 100")

        for value in (
            settings.path_tolerance_deg,
            settings.goal_tolerance_deg,
            settings.max_lateness_s,
            settings.feedback_timeout_s,
            settings.heartbeat_timeout_s,
            settings.goal_timeout_s,
            settings.start_tolerance_deg,
        ):
            if type(value) not in (int, float):
                raise ValueError("Execution settings must be numeric")
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Execution settings must be finite and positive")

        guard()
        if robot.is_all_servo_enable() != 1:
            raise RuntimeError("Servos are not confirmed enabled")
        if robot.get_fresh_mode() != 1:
            raise RuntimeError("Latest-command mode is not confirmed")

        measured = measure()
        validate_trajectory(
            trajectory, measured, lower_deg, upper_deg,
            start_tolerance_deg=settings.start_tolerance_deg,
        )

        points = trajectory["points"]
        times = [
            p["time_from_start"]["sec"]
            + p["time_from_start"]["nanosec"] / 1e9
            for p in points
        ]
        targets = [
            [math.degrees(v) for v in p["positions"]]
            for p in points
        ]

        def reference(elapsed):
            # Used for monitoring between the supplied waypoints.
            if elapsed >= times[-1]:
                return targets[-1]

            for i in range(1, len(times)):
                if elapsed <= times[i]:
                    fraction = (
                        (elapsed - times[i - 1])
                        / (times[i] - times[i - 1])
                    )
                    fraction = max(0.0, min(1.0, fraction))
                    return [
                        a + fraction * (b - a)
                        for a, b in zip(targets[i - 1], targets[i])
                    ]

            return targets[-1]

        started = clock()
        if step_and_settle or approach_segments:
            max_step = 5.0 if approach_segments else settings.path_tolerance_deg - settings.goal_tolerance_deg
            if max_step <= 0 or any(
                max(abs(a - b) for a, b in zip(previous, target)) > max_step
                for previous, target in zip(targets, targets[1:])
            ):
                raise ValueError("Waypoint spacing exceeds the step-and-settle tracking margin")

            for index, target in enumerate(targets[1:], start=1):
                guard()
                tolerance = settings.goal_tolerance_deg
                if approach_segments:
                    previous = targets[index - 1]
                    lower = [min(a, b) - 2.0 for a, b in zip(previous, target)]
                    upper = [max(a, b) + 2.0 for a, b in zip(previous, target)]
                    if any(not lo <= x <= hi for x, lo, hi in zip(measured, lower, upper)):
                        raise RuntimeError(f"Waypoint {index} start is outside the checked joint range")
                    if index < len(targets) - 1:
                        tolerance = 2.0
                deadline = clock() + settings.goal_timeout_s
                motion_requested = True
                robot.send_angles(target, settings.sdk_speed)
                recent = deque(maxlen=5)
                while True:
                    measured = measure()
                    now = clock()
                    if now >= deadline:
                        raise RuntimeError(f"Waypoint {index} did not settle before its deadline")
                    error = max(abs(a - b) for a, b in zip(measured, target))
                    report_feedback(now - started, measured, target)
                    if approach_segments:
                        if any(not lo <= x <= hi for x, lo, hi in zip(measured, lower, upper)):
                            raise RuntimeError(f"Waypoint {index} left the checked joint range")
                    elif error > settings.path_tolerance_deg:
                        raise RuntimeError(f"Waypoint {index} tracking error: {error:.3f} degrees")
                    if error <= tolerance:
                        recent.append(measured)
                        if len(recent) == recent.maxlen and all(
                            max(joint) - min(joint) <= 0.1 for joint in zip(*recent)
                        ):
                            break
                    else:
                        recent.clear()
                    sleep(min(0.05, deadline - now))

            return {
                "status": "succeeded",
                "stop_requested": False,
                "final_error_deg": error,
            }

        next_point = 0
        settled = 0

        while True:
            measured = measure()
            elapsed = clock() - started
            desired = reference(elapsed)

            error = max(
                abs(actual - target)
                for actual, target in zip(measured, desired)
            )
            report_feedback(elapsed, measured, desired)

            if error > settings.path_tolerance_deg:
                raise RuntimeError(
                    "Tracking error: {:.3f} degrees".format(error)
                )

            guard()
            elapsed = clock() - started

            if next_point < len(points) and elapsed >= times[next_point]:
                if elapsed - times[next_point] > settings.max_lateness_s:
                    raise RuntimeError("Trajectory command deadline missed")

                if (
                    next_point + 1 < len(points)
                    and elapsed >= times[next_point + 1]
                ):
                    raise RuntimeError("Multiple waypoint deadlines missed")

                motion_requested = True
                robot.send_angles(
                    targets[next_point], settings.sdk_speed
                )
                guard()

                if (
                    clock() - started - times[next_point]
                    > settings.max_lateness_s
                ):
                    raise RuntimeError("SDK command exceeded deadline")

                next_point += 1

            if next_point == len(points):
                final_error = max(
                    abs(actual - target)
                    for actual, target in zip(measured, targets[-1])
                )
                settled = (
                    settled + 1
                    if final_error <= settings.goal_tolerance_deg
                    else 0
                )

                if settled >= 3:
                    return {
                        "status": "succeeded",
                        "measured_angles_deg": measured,
                        "final_error_deg": final_error,
                        "elapsed_sec": clock() - started,
                    }

                if clock() - started > times[-1] + settings.goal_timeout_s:
                    raise RuntimeError("Final position was not reached")

            wait = 0.05
            if next_point < len(points):
                wait = min(
                    wait,
                    max(0.0, times[next_point] - (clock() - started)),
                )
            sleep(wait)

    except (Exception, KeyboardInterrupt) as exc:
        result = {
            "status": "failed",
            "error": str(exc),
            "stop_requested": motion_requested,
        }

        if motion_requested:
            try:
                robot.stop()
            except Exception as stop_error:
                result["stop_error"] = str(stop_error)

        return result
