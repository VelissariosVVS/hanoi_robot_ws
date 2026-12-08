#!/usr/bin/env python3
"""Prepare a segmented RViz preview of the seven-transfer empty-board plan."""

import argparse
from copy import deepcopy
from itertools import islice
import json
import math
from pathlib import Path
import time

# ROS 2 communication.
import rclpy

# MoveIt trajectory messages.
from moveit_msgs.msg import DisplayTrajectory, RobotTrajectory

# Service for checking whether a robot configuration is valid.
from moveit_msgs.srv import GetStateValidity

# QoS configuration for receiving previously published trajectories.
from rclpy.qos import DurabilityPolicy, QoSProfile

# Convert ROS messages into Python dictionaries.
from rosidl_runtime_py.convert import message_to_ordereddict

# Convert Python dictionaries back into ROS messages.
from rosidl_runtime_py.set_message import set_message_fields

# Generate intermediate configurations between two joint targets.
from prepare_approach_segments import segment_samples

# Maximum angular travel and expected MTC stage ordering.
from puzzle_plan import MAX_STEP_DEG, stage_order

# Expected joint names and ordering.
from trajectory_validation import JOINT_NAMES

# Subscriber that receives the MTC trajectory.
from validate_planned_trajectory import PlanReceiver


# ============================================================
# 1. TRAJECTORY TARGET SELECTION
# ============================================================

def select_indices(points):
    """Keep stage endpoints and cap joint travel between consecutive targets."""

    # A motion stage must contain at least one configuration.
    if not points:
        raise ValueError("Empty motion stage")

    # Always preserve the first trajectory point.
    indices = [0]

    # Accumulated joint-space travel since the last selected target.
    travel = 0.0

    # Iterate through consecutive original trajectory configurations.
    for index in range(1, len(points)):

        # Extract the seven joint angles of both configurations.
        previous = points[index - 1].positions
        current = points[index].positions

        # Calculate the absolute angular difference for every joint.
        # Convert from radians to degrees and keep the largest difference.
        step = max(
            math.degrees(abs(b - a))
            for a, b in zip(previous, current)
        )

        # Reject the original trajectory if an individual interval
        # already exceeds the maximum permitted angular travel.
        if step > MAX_STEP_DEG:
            raise ValueError(
                f"Source interval {index - 1}–{index} exceeds 5°"
            )

        # If adding this interval exceeds the travel limit,
        # preserve the previous configuration as a new target.
        if travel + step > MAX_STEP_DEG:

            indices.append(index - 1)

            # Begin accumulating travel for the next segment.
            travel = 0.0

        # Add the current interval's displacement.
        travel += step

    # Always preserve the final configuration of the MTC stage.
    if indices[-1] != len(points) - 1:
        indices.append(len(points) - 1)

    # Return indices into the original trajectory.
    return indices


# ============================================================
# 2. RVIZ VISUALIZATION
# ============================================================

def display(node, preview, qos):

    # Create a publisher for the segmented trajectory.
    publisher = node.create_publisher(
        DisplayTrajectory,
        "/segmented_puzzle_preview",
        qos
    )

    # Publish the trajectory for RViz visualization.
    publisher.publish(preview)

    # Inform the user which topic to select in RViz.
    print(
        "Set RViz Planned Path → Trajectory Topic "
        "to /segmented_puzzle_preview.",
        flush=True
    )

    # Keep the node and publisher active.
    rclpy.spin(node)


# ============================================================
# 3. LOAD A PREVIOUSLY SAVED PREVIEW
# ============================================================

def load_preview(path):

    # Read the saved JSON document.
    document = json.loads(
        path.read_text(encoding="utf-8")
    )

    # Ensure this file is a preview rather than an execution package.
    if document.get("preview_only") is not True:
        raise ValueError(
            "Expected a saved seven-transfer preview"
        )

    # Validate the expected number of motion stages.
    stage_order(
        len(document["stages"]),
        "initial_pose"
    )

    # Create a ROS trajectory visualization message.
    preview = DisplayTrajectory(
        model_id="myarm_300_pi"
    )

    # Reconstruct every saved motion stage.
    for stage in document["stages"]:

        # Create an empty ROS robot trajectory.
        motion = RobotTrajectory()

        # Populate its JointTrajectory message from the JSON dictionary.
        set_message_fields(
            motion.joint_trajectory,
            stage["trajectory"]
        )

        # Add the reconstructed trajectory to the preview.
        preview.trajectory.append(motion)

    # Obtain the first trajectory of the task.
    first = preview.trajectory[0].joint_trajectory

    # Restore the robot's initial joint names.
    preview.trajectory_start.joint_state.name = (
        first.joint_names
    )

    # Restore the initial joint positions from the first waypoint.
    preview.trajectory_start.joint_state.position = (
        first.points[0].positions
    )

    return preview


# ============================================================
# 4. MAIN FUNCTION
# ============================================================

def main():

    # Create the command-line argument parser.
    parser = argparse.ArgumentParser(
        description=__doc__
    )

    # Path to the preview JSON file.
    parser.add_argument(
        "output",
        type=Path,
        help="Preview-only JSON file"
    )

    # These two modes cannot be selected simultaneously.
    mode = parser.add_mutually_exclusive_group()

    # Validate and export without displaying the result.
    mode.add_argument(
        "--no-display",
        action="store_true",
        help="Exit after validation and export"
    )

    # Display a previously saved preview.
    mode.add_argument(
        "--replay",
        action="store_true",
        help="Display a saved preview"
    )

    args = parser.parse_args()

    # Initialize ROS 2.
    rclpy.init()

    # Allow receiving an already-published plan while its publisher
    # remains active.
    qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL
    )

    # Subscribe to the complete MTC dry-run trajectory.
    node = PlanReceiver(
        "/seven_transfer_dry_run/plan",
        qos
    )

    try:

        # ----------------------------------------------------
        # REPLAY MODE
        # ----------------------------------------------------

        # If replay was requested, load the saved JSON and display it.
        # No new MTC trajectory or collision validation is required.
        if args.replay:

            display(
                node,
                load_preview(args.output),
                qos
            )

            return

        # ----------------------------------------------------
        # RECEIVE THE COMPLETE MTC PLAN
        # ----------------------------------------------------

        # Wait up to 120 seconds.
        deadline = time.monotonic() + 120

        while (
            rclpy.ok()
            and node.plan is None
            and time.monotonic() < deadline
        ):

            # Process ROS callbacks so the subscriber can receive data.
            rclpy.spin_once(
                node,
                timeout_sec=0.2
            )

        # Stop if no trajectory was received.
        if node.plan is None:
            raise RuntimeError(
                "No seven-transfer dry-run plan received"
            )

        # Obtain labels for the expected motion stages.
        order = stage_order(
            len(node.plan.trajectory),
            "initial_pose"
        )

        # ----------------------------------------------------
        # CONNECT TO MOVEIT COLLISION VALIDATION
        # ----------------------------------------------------

        client = node.create_client(
            GetStateValidity,
            "/check_state_validity"
        )

        # Wait for MoveIt to provide the service.
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError(
                "MoveIt state validity service is unavailable"
            )

        # ----------------------------------------------------
        # PREPARE THE PREVIEW
        # ----------------------------------------------------

        # Copy the original plan so we can reduce its points
        # without modifying the received MTC solution.
        preview = deepcopy(node.plan)

        # Store information for each reduced trajectory stage.
        stages = []

        # Associate each initial joint name with its position.
        last = dict(zip(
            preview.trajectory_start.joint_state.name,
            preview.trajectory_start.joint_state.position,
        ))

        # Arrange the initial positions in the expected joint order.
        previous = [
            last[name]
            for name in JOINT_NAMES
        ]

        # ----------------------------------------------------
        # PROCESS EVERY MTC MOTION STAGE
        # ----------------------------------------------------

        for (transfer, stage), motion in zip(
            order,
            preview.trajectory
        ):

            # Extract the joint trajectory.
            trajectory = motion.joint_trajectory

            # Verify the expected joint names and ordering.
            # Reject unexpected MultiDOF trajectories.
            if (
                list(trajectory.joint_names) != JOINT_NAMES
                or motion.multi_dof_joint_trajectory.points
            ):
                raise ValueError(
                    f"Unexpected joints in transfer "
                    f"{transfer} {stage}"
                )

            # Extract all original trajectory points.
            points = trajectory.points

            # Ensure the trajectory is not empty and every configuration
            # contains seven finite joint positions.
            if not points or any(
                len(p.positions) != len(JOINT_NAMES)
                or not all(map(math.isfinite, p.positions))
                for p in points
            ):
                raise ValueError(
                    f"Invalid positions in transfer "
                    f"{transfer} {stage}"
                )

            # Verify that this stage begins where the previous stage ended.
            # The numerical tolerance is 0.0001 radians per joint.
            if any(
                abs(a - b) > 1e-4
                for a, b in zip(
                    previous,
                    points[0].positions
                )
            ):
                raise ValueError(
                    f"Discontinuity before transfer "
                    f"{transfer} {stage}"
                )

            # ------------------------------------------------
            # SELECT EXECUTION TARGETS
            # ------------------------------------------------

            # Select original trajectory indices using the
            # accumulated angular-travel limit.
            indices = select_indices(points)

            # Extract the corresponding trajectory points.
            selected = [
                points[i]
                for i in indices
            ]

            # ------------------------------------------------
            # VALIDATE INTERMEDIATE CONFIGURATIONS
            # ------------------------------------------------

            # Examine every consecutive pair of selected targets.
            for segment, (start, target) in enumerate(
                zip(selected, selected[1:]),
                start=1
            ):

                # Take only the first 41 samples.
                # These represent synchronized joint interpolation.
                #
                # The wider independent-joint checks are performed
                # during physical execution package preparation.
                for pose in islice(
                    segment_samples(
                        start.positions,
                        target.positions
                    ),
                    41
                ):

                    # Create a MoveIt state-validity request.
                    request = GetStateValidity.Request()

                    # Validate the arm planning group.
                    request.group_name = "arm"

                    # Apply the supplied joints as a robot-state update.
                    request.robot_state.is_diff = True

                    # Specify the seven arm joint names.
                    request.robot_state.joint_state.name = JOINT_NAMES

                    # Specify the sampled joint configuration.
                    request.robot_state.joint_state.position = pose

                    # Send the configuration to MoveIt.
                    future = client.call_async(request)

                    # Wait for the response.
                    rclpy.spin_until_future_complete(
                        node,
                        future,
                        timeout_sec=5
                    )

                    # Reject the operation if no response is received.
                    if not future.done() or future.result() is None:
                        raise RuntimeError(
                            "MoveIt state validity request timed out"
                        )

                    # Reject any configuration MoveIt considers invalid.
                    if not future.result().valid:

                        # Obtain information about collision pairs.
                        contacts = ", ".join(
                            f"{c.contact_body_1} / "
                            f"{c.contact_body_2}"
                            for c in future.result().contacts
                        )

                        raise ValueError(
                            f"Transfer {transfer} {stage}, "
                            f"segment {segment} is invalid "
                            f"({contacts})"
                        )

            # ------------------------------------------------
            # SAVE THE REDUCED STAGE
            # ------------------------------------------------

            # Preserve the final configuration for checking
            # continuity with the next stage.
            previous = points[-1].positions

            # Replace the full trajectory with the selected points.
            trajectory.points = selected

            # Store the reduced trajectory and its metadata.
            stages.append({

                # Hanoi transfer number.
                "transfer": transfer,

                # Motion stage name.
                "stage": stage,

                # Number of points before reduction.
                "source_point_count": len(points),

                # Selected indices from the original trajectory.
                "source_indices": indices,

                # Convert the ROS trajectory into a dictionary.
                "trajectory": message_to_ordereddict(
                    trajectory
                ),
            })

            # Report how many trajectory points were removed.
            print(
                f"Transfer {transfer} {stage}: "
                f"{len(points)} → {len(selected)} points",
                flush=True
            )

        # ----------------------------------------------------
        # EXPORT THE PREVIEW
        # ----------------------------------------------------

        # Mode "x" creates a new file and rejects overwriting
        # an existing file.
        with args.output.open(
            "x",
            encoding="utf-8"
        ) as output:

            # Mark this document as visualization-only.
            json.dump(
                {
                    "preview_only": True,
                    "stages": stages
                },
                output,
                indent=2
            )

            output.write("\n")

        print(
            f"Saved {len(stages)} stages to {args.output}",
            flush=True
        )

        # Display the resulting trajectory unless disabled.
        if not args.no_display:
            display(node, preview, qos)

    # Handle expected errors.
    except (
        KeyError,
        RuntimeError,
        ValueError,
        OSError
    ) as error:

        parser.exit(
            1,
            f"Preview failed: {error}\n"
        )

    # Allow the user to terminate visualization with Ctrl+C.
    except KeyboardInterrupt:
        pass

    finally:

        # Release ROS resources.
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


# Execute main only when running this file directly.
if __name__ == "__main__":
    main()