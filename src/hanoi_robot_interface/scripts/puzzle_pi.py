"""Pi helpers shared by the read-only validator and the execution launcher."""

# Linux file-locking functionality.
import fcntl

# Read JSON configuration files.
import json

# Mathematical operations and angular unit conversion.
import math

# Create functions that support the Python "with" statement.
from contextlib import contextmanager

# Manage filesystem paths.
from pathlib import Path

# Load and validate the prepared trajectory execution package.
from puzzle_plan import load_package

# Starting and stage-position tolerance, and joint data validation.
from trajectory_validation import PUZZLE_STAGE_TOLERANCE_DEG, seven_numbers


# ============================================================
# 1. ESTABLISH EXCLUSIVE ROBOT COMMUNICATION
# ============================================================

@contextmanager
def connected_arm():

    # Import the Elephant Robotics hardware interface locally.
    from pymycobot.myarm import MyArm

    # Open or create a lock file on the Raspberry Pi.
    #
    # Other cooperating scripts must acquire the same lock
    # before accessing the robot.
    with Path("/tmp/myarm-ttyAMA0.lock").open("a") as lock:

        # Acquire an exclusive, non-blocking advisory lock.
        #
        # LOCK_EX: Exclusive ownership of the lock.
        # LOCK_NB: Raise an exception immediately if unavailable.
        #
        # This prevents cooperating processes from accessing
        # the robot simultaneously.
        fcntl.flock(
            lock,
            fcntl.LOCK_EX | fcntl.LOCK_NB
        )

        # Initialize communication with the physical robot.
        #
        # Serial device: /dev/ttyAMA0
        # Baud rate: 115200 bits per second.
        arm = MyArm("/dev/ttyAMA0", 115200)

        try:

            # Provide the connected robot object to the caller.
            #
            # Example:
            #
            # with connected_arm() as arm:
            #     angles = arm.get_angles()
            #
            # The serial connection and file lock remain active
            # while the caller executes its code.
            yield arm

        finally:

            # Close the serial connection when the caller
            # exits the context, even if an exception occurs.
            arm.close()

        # Leaving the surrounding "with" block closes the
        # lock file and releases the exclusive lock.


# ============================================================
# 2. LOAD AND VALIDATE THE EXECUTION PACKAGE
# ============================================================

def validated_package(folder):

    # Import the manufacturer's Python SDK.
    import pymycobot

    # Locate robot_limit.json inside the installed SDK directory.
    path = Path(pymycobot.__file__).with_name(
        "robot_limit.json"
    )

    # Read the JSON configuration and extract the limits
    # associated with the MyArm robot model.
    limits = json.loads(
        path.read_text(encoding="utf-8")
    )["MyArm"]

    # Extract minimum and maximum permitted joint angles.
    #
    # Both arrays are expressed in degrees.
    lower, upper = limits["angles_min"], limits["angles_max"]

    # Load and validate the execution package using
    # the manufacturer's joint limits.
    #
    # The detailed validation is implemented in puzzle_plan.py.
    stages, digest = load_package(
        folder,
        lower,
        upper
    )

    # Return the validated motion stages, package checksum
    # and joint limits to the calling script.
    return stages, digest, lower, upper


# ============================================================
# 3. VERIFY THE PHYSICAL ROBOT'S STARTING CONFIGURATION
# ============================================================

def check_start(arm, first_stage):

    # Extract the first waypoint of the first MTC motion stage.
    #
    # MoveIt joint positions are expressed in radians.
    desired = first_stage["trajectory"]["points"][0]["positions"]

    # Read the actual joint angles from the physical robot.
    #
    # The SDK returns angles in degrees.
    # seven_numbers() validates the returned joint data.
    measured = seven_numbers(
        arm.get_angles(),
        "Measured angles"
    )

    # Convert the desired angles from radians to degrees.
    #
    # Calculate the absolute error for each joint and keep
    # the largest error across all seven joints.
    #
    # This corresponds to the infinity norm of the
    # joint configuration error vector.
    error = max(
        abs(math.degrees(a) - b)
        for a, b in zip(desired, measured)
    )

    # Report the measured maximum error and permitted tolerance.
    print(
        f"Measured start error {error:.3f}° "
        f"(limit {PUZZLE_STAGE_TOLERANCE_DEG:.3f}°)"
    )

    # Reject execution if the robot is too far from the
    # starting configuration used during motion planning.
    if error > PUZZLE_STAGE_TOLERANCE_DEG:

        raise ValueError(
            "Measured start differs from the plan. "
            "Replan from the current pose."
        )