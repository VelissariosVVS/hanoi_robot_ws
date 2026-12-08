"""Validate joint trajectories without executing them."""

import math


JOINT_NAMES = [
    "joint1_to_base",
    "joint2_to_joint1",
    "joint3_to_joint2",
    "joint4_to_joint3",
    "joint5_to_joint4",
    "joint6_to_joint5",
    "joint7_to_joint6",
]

# Initial project validation caps, not manufacturer hardware ratings.
MAX_VELOCITY = 0.1          # rad/s
MAX_ACCELERATION = 0.05    # rad/s^2
START_TOLERANCE_DEG = 0.5
PUZZLE_STAGE_TOLERANCE_DEG = 1.5
EPSILON = 1e-6


def seven_numbers(values, label):
    if not (
        isinstance(values, (list, tuple))
        and len(values) == 7
        and all(
            type(value) in (int, float) and math.isfinite(value)
            for value in values
        )
    ):
        raise ValueError("{} must contain seven finite numbers".format(label))
    return list(values)


def validate_trajectory(
    trajectory, measured_deg, lower_deg, upper_deg, *,
    start_tolerance_deg=START_TOLERANCE_DEG,
):
    """Return validation results, or raise ValueError on rejection."""
    measured = seven_numbers(measured_deg, "Measured angles")
    lower = seven_numbers(lower_deg, "Lower reference limits")
    upper = seven_numbers(upper_deg, "Upper reference limits")

    if any(lo >= hi for lo, hi in zip(lower, upper)):
        raise ValueError("Invalid reference limits")

    if not isinstance(trajectory, dict):
        raise ValueError("Expected a trajectory object")
    if trajectory.get("joint_names") != JOINT_NAMES:
        raise ValueError("Joint names/order do not match the robot")

    header = trajectory.get("header", {})
    if not isinstance(header, dict):
        raise ValueError("Invalid trajectory header")
    stamp = header.get("stamp", {"sec": 0, "nanosec": 0})
    if stamp != {"sec": 0, "nanosec": 0}:
        raise ValueError("Scheduled start timestamps are not supported")

    points = trajectory.get("points")
    if not isinstance(points, list) or len(points) < 2:
        raise ValueError("Expected at least two trajectory points")

    previous_time = None
    previous_positions = None
    optional_presence = None
    first_positions = None

    for index, point in enumerate(points):
        if not isinstance(point, dict):
            raise ValueError("Invalid point {}".format(index))

        positions = seven_numbers(point.get("positions"), "Positions")
        degrees = [math.degrees(value) for value in positions]

        if any(
            value < lo - EPSILON or value > hi + EPSILON
            for value, lo, hi in zip(degrees, lower, upper)
        ):
            raise ValueError("Position limit exceeded at point {}".format(index))

        duration = point.get("time_from_start")
        if not isinstance(duration, dict):
            raise ValueError("Missing time_from_start")

        sec = duration.get("sec")
        nanosec = duration.get("nanosec")
        if not (
            type(sec) is int and sec >= 0
            and type(nanosec) is int and 0 <= nanosec < 1_000_000_000
        ):
            raise ValueError("Invalid trajectory duration")

        current_time = sec * 1_000_000_000 + nanosec

        if index == 0:
            if current_time != 0:
                raise ValueError("First point must be at time zero")
            first_positions = degrees
        else:
            if current_time <= previous_time:
                raise ValueError("Point times must strictly increase")

            seconds = (current_time - previous_time) / 1e9
            if any(
                abs(b - a) / seconds > MAX_VELOCITY + EPSILON
                for a, b in zip(previous_positions, positions)
            ):
                raise ValueError("Segment average velocity exceeds project cap")

        presence = []
        for field, cap in (
            ("velocities", MAX_VELOCITY),
            ("accelerations", MAX_ACCELERATION),
        ):
            values = point.get(field, [])
            if not isinstance(values, list):
                raise ValueError("{} must be an array".format(field))
            presence.append(bool(values))
            if values:
                values = seven_numbers(values, field)
                if any(abs(value) > cap + EPSILON for value in values):
                    raise ValueError("{} exceed project cap".format(field))

        if presence[1] and not presence[0]:
            raise ValueError("Accelerations require velocities")
        if optional_presence is None:
            optional_presence = presence
        elif presence != optional_presence:
            raise ValueError("Optional fields must be consistent across points")

        if point.get("effort", []) != []:
            raise ValueError("Effort commands are not supported")

        previous_time = current_time
        previous_positions = positions

    start_error = max(
        abs(planned - actual)
        for planned, actual in zip(first_positions, measured)
    )
    if start_error > start_tolerance_deg:
        raise ValueError(
            "Starting posture mismatch: {:.3f} degrees".format(start_error)
        )

    return {
        "validation_only": True,
        "point_count": len(points),
        "duration_sec": previous_time / 1e9,
        "max_start_error_deg": start_error,
    }
