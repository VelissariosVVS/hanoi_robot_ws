#!/usr/bin/env python3
"""Check selected first-ring waypoints in MoveIt and export them for the Pi."""

import argparse
import hashlib
import json
import math
from itertools import product
from pathlib import Path

# Expected seven joint names in the correct order.
from trajectory_validation import JOINT_NAMES


# ============================================================
# 1. GENERATE INTERMEDIATE JOINT CONFIGURATIONS
# ============================================================

def segment_samples(start, target):
    """Sample synchronized motion and independent joint progress with a 2° margin."""

    # Convert the assumed angular uncertainty margin to radians.
    margin = math.radians(2.0)

    # --------------------------------------------------------
    # Synchronized joint interpolation
    # --------------------------------------------------------

    # Divide the interval between start and target into
    # 40 equal parts, producing 41 configurations.
    for step in range(41):

        # Linear interpolation in joint space:
        #
        # q(t) = q_start + t * (q_target - q_start)
        #
        # All joints complete the same fraction of their movement.
        yield [
            a + (b - a) * (step / 40)
            for a, b in zip(start, target)
        ]

    # --------------------------------------------------------
    # Independent joint progress
    # --------------------------------------------------------

    # For each joint, define three representative positions:
    #
    # 1. Minimum endpoint minus 2 degrees.
    # 2. Midpoint between the endpoints.
    # 3. Maximum endpoint plus 2 degrees.
    #
    # The Cartesian product generates every combination
    # of these values across all seven joints.
    #
    # Number of configurations: 3^7 = 2187.
    #
    # These samples account for possible asynchronous joint
    # movement and an assumed angular uncertainty margin.
    # They do not certify the entire continuous region.
    yield from product(*[
        (
            min(a, b) - margin,
            (a + b) / 2,
            max(a, b) + margin
        )
        for a, b in zip(start, target)
    ])


# ============================================================
# 2. VALIDATE AND PREPARE THE SEGMENTED TRAJECTORY
# ============================================================

def prepare(document, indices, check):

    # Verify that the input uses the expected format,
    # belongs to the myArm robot and has not already
    # been converted into a specific segmented motion mode.
    if (
        document.get("schema_version") != 1
        or document.get("robot_model") != "myarm_300_pi"
        or "motion_mode" in document
    ):
        raise ValueError(
            "Expected a full myArm trajectory export"
        )

    # Extract the complete original trajectory.
    trajectory = document["trajectory"]

    # Verify joint names and their ordering.
    if trajectory["joint_names"] != JOINT_NAMES:
        raise ValueError(
            "Unexpected joint names or order"
        )

    # Extract all original trajectory points.
    points = trajectory["points"]

    # --------------------------------------------------------
    # Validate the manually selected waypoint indices.
    # --------------------------------------------------------

    # Require:
    # - At least two selected points.
    # - The first original trajectory point.
    # - The final original trajectory point.
    # - Strictly increasing indices.
    if (
        len(indices) < 2
        or indices[0] != 0
        or indices[-1] != len(points) - 1
        or any(
            a >= b
            for a, b in zip(indices, indices[1:])
        )
    ):
        raise ValueError(
            "Select increasing indices from 0 "
            "through the final source index"
        )

    # Extract the selected trajectory points.
    selected = [
        points[index]
        for index in indices
    ]

    # Extract their joint position arrays.
    positions = [
        point["positions"]
        for point in selected
    ]

    # Verify that every waypoint contains exactly seven
    # finite joint angles.
    if any(
        len(p) != len(JOINT_NAMES)
        or not all(map(math.isfinite, p))
        for p in positions
    ):
        raise ValueError(
            "Expected seven finite joint positions per waypoint"
        )

    # --------------------------------------------------------
    # Construct consecutive hardware motion segments.
    # --------------------------------------------------------

    # Example:
    # [q0, q1, q2, q3]
    #
    # becomes:
    # [(q0, q1), (q1, q2), (q2, q3)]
    segments = list(
        zip(positions, positions[1:])
    )

    # --------------------------------------------------------
    # Validate maximum angular waypoint spacing.
    # --------------------------------------------------------

    for number, (start, target) in enumerate(
        segments,
        start=1
    ):

        # Calculate the maximum absolute angular difference
        # between corresponding joints at the two endpoints.
        #
        # Reject the segment if any joint changes by more
        # than 5 degrees.
        if max(
            abs(math.degrees(b - a))
            for a, b in zip(start, target)
        ) > 5.0:

            raise ValueError(
                f"Segment {number} exceeds "
                "the runner's 5° waypoint spacing"
            )

    # --------------------------------------------------------
    # Validate intermediate configurations using MoveIt.
    # --------------------------------------------------------

    for number, (start, target) in enumerate(
        segments,
        start=1
    ):

        # Generate synchronized interpolation samples and
        # independent-joint samples for the current segment.
        for sample, pose in enumerate(
            segment_samples(start, target),
            start=1
        ):

            # Send the sampled configuration to the supplied
            # MoveIt state-validity checking function.
            result = check(list(pose))

            # Stop immediately if MoveIt reports an invalid state.
            if not result.valid:

                # Extract available collision contact information.
                contacts = ", ".join(
                    f"{c.contact_body_1} / {c.contact_body_2}"
                    for c in result.contacts
                )

                # Report the exact segment and sample that failed.
                raise ValueError(
                    f"Segment {number}, sample {sample} "
                    f"is invalid ({contacts})"
                )

        # Report successful validation of the current segment.
        print(
            f"Checked segment {number}/{len(segments)}",
            flush=True
        )

    # --------------------------------------------------------
    # Return the segmented trajectory document.
    # --------------------------------------------------------

    return {

        # Preserve the original document metadata.
        **document,

        # Preserve the trajectory metadata but replace its
        # original points with the selected waypoints.
        "trajectory": {
            **trajectory,
            "points": selected
        },

        # Identify this document as a segmented approach plan.
        "motion_mode": "first_ring_approach_segments",
    }


# ============================================================
# 3. MAIN FUNCTION
# ============================================================

def main():

    # Create the command-line argument parser.
    parser = argparse.ArgumentParser(
        description=__doc__
    )

    # Input: full-resolution approach trajectory JSON.
    parser.add_argument(
        "source",
        type=Path
    )

    # Output: validated segmented trajectory JSON.
    parser.add_argument(
        "output",
        type=Path
    )

    # Selected original trajectory indices.
    #
    # nargs="+" accepts one or more integer arguments.
    parser.add_argument(
        "indices",
        type=int,
        nargs="+"
    )

    args = parser.parse_args()

    # Import ROS dependencies locally.
    #
    # This allows other scripts to import segment_samples()
    # without executing these ROS-related imports here.
    import rclpy
    from moveit_msgs.srv import GetStateValidity

    # Initialize ROS 2.
    rclpy.init()

    # Create the ROS node.
    node = rclpy.create_node(
        "prepare_approach_segments"
    )

    try:

        # ----------------------------------------------------
        # Connect to MoveIt's state-validity service.
        # ----------------------------------------------------

        client = node.create_client(
            GetStateValidity,
            "/check_state_validity"
        )

        # Wait up to five seconds for MoveIt to provide
        # the requested service.
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError(
                "MoveIt state validity service is unavailable"
            )

        # ----------------------------------------------------
        # Define the configuration-checking function.
        # ----------------------------------------------------

        def check(positions):

            # Create a state-validity service request.
            request = GetStateValidity.Request()

            # Specify the robot's arm planning group.
            request.group_name = "arm"

            # Apply the supplied joint configuration as
            # an update to the current robot state.
            request.robot_state.is_diff = True

            # Specify the expected seven joint names.
            request.robot_state.joint_state.name = JOINT_NAMES

            # Specify the configuration to be validated.
            request.robot_state.joint_state.position = positions

            # Send the request asynchronously.
            future = client.call_async(request)

            # Process ROS callbacks until MoveIt responds
            # or the five-second timeout expires.
            rclpy.spin_until_future_complete(
                node,
                future,
                timeout_sec=5
            )

            # Ensure a response was received.
            if not future.done() or future.result() is None:
                raise RuntimeError(
                    "MoveIt state validity request timed out"
                )

            # Return the complete service response,
            # including validity and available contacts.
            return future.result()

        # ----------------------------------------------------
        # Read the original full-resolution trajectory.
        # ----------------------------------------------------

        document = json.loads(
            args.source.read_text(encoding="utf-8")
        )

        # ----------------------------------------------------
        # Validate and prepare the selected segments.
        # ----------------------------------------------------

        reviewed = prepare(
            document,
            args.indices,
            check
        )

        # ----------------------------------------------------
        # Convert the validated document into JSON bytes.
        # ----------------------------------------------------

        # indent=2 produces readable JSON.
        # allow_nan=False rejects invalid numerical values.
        # encode("utf-8") converts the text into bytes.
        encoded = (
            json.dumps(
                reviewed,
                indent=2,
                allow_nan=False
            ) + "\n"
        ).encode("utf-8")

        # ----------------------------------------------------
        # Save the validated trajectory.
        # ----------------------------------------------------

        # Mode "xb" creates a new binary file and rejects
        # overwriting an existing file.
        with args.output.open("xb") as output:
            output.write(encoded)

        # ----------------------------------------------------
        # Calculate and print the trajectory checksum.
        # ----------------------------------------------------

        # SHA-256 produces a fingerprint of the exact bytes
        # written to the output file.
        #
        # The hardware runner can compare this fingerprint
        # against the reviewed checksum before execution.
        print(
            f"{hashlib.sha256(encoded).hexdigest()}  "
            f"{args.output}"
        )

        # Successful execution.
        return 0

    # Handle expected preparation and validation errors.
    except (
        OSError,
        ValueError,
        KeyError,
        TypeError,
        RuntimeError
    ) as error:

        parser.exit(
            1,
            f"Segment preparation failed: {error}\n"
        )

    finally:

        # Always release the ROS node.
        node.destroy_node()

        # Shut down ROS if it is still running.
        if rclpy.ok():
            rclpy.shutdown()


# Execute main only when the script is run directly.
if __name__ == "__main__":
    raise SystemExit(main())