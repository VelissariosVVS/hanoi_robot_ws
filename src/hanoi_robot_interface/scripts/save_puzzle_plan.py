#!/usr/bin/env python3

"""
Save the complete empty-board MTC solution for later segment preparation.

This script:
1. Waits for the full MTC solution.
2. Reads planner parameters.
3. Reads the real/planned starting joint state.
4. Stores every trajectory point from every MTC stage.
5. Saves everything into a JSON file.
"""

import argparse
from pathlib import Path
import time

import rclpy

# Used to verify that ROS parameters have the expected types.
from rcl_interfaces.msg import ParameterType

# ROS service used to request parameters from another node.
from rcl_interfaces.srv import GetParameters

# QoS settings for receiving the already-published MTC plan.
from rclpy.qos import DurabilityPolicy, QoSProfile

# Converts ROS messages into normal Python dictionaries
# so that they can be stored as JSON.
from rosidl_runtime_py.convert import message_to_ordereddict


# Project-specific helper functions.
from puzzle_moveit import call, scene_digest, service

# Helpers related to the structure/order of the MTC stages
# and saving JSON files.
from puzzle_plan import ordered_stages, stage_order, write_json

# The expected seven robot joint names in the correct order.
from trajectory_validation import JOINT_NAMES

# ROS node that listens for the planned MTC solution.
from validate_planned_trajectory import PlanReceiver


def main():

    # ---------------------------------------------------------
    # 1. Read the output filename from the command line.
    #
    # Example:
    #
    # python3 save_plan.py my_plan.json
    #
    # args.output will then be:
    # Path("my_plan.json")
    # ---------------------------------------------------------

    parser = argparse.ArgumentParser(description=__doc__)

    parser.add_argument(
        "output",
        type=Path
    )

    args = parser.parse_args()


    # ---------------------------------------------------------
    # 2. Start ROS 2.
    # ---------------------------------------------------------

    rclpy.init()


    # ---------------------------------------------------------
    # 3. Create a node that listens for the complete MTC plan.
    #
    # Topic:
    #
    # /seven_transfer_dry_run/plan
    #
    # TRANSIENT_LOCAL means that if the plan was already published
    # shortly before this node started, the subscriber can still
    # receive the stored message.
    # ---------------------------------------------------------

    node = PlanReceiver(
        "/seven_transfer_dry_run/plan",
        QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
    )


    try:

        # -----------------------------------------------------
        # 4. Wait up to 120 seconds for an MTC solution.
        # -----------------------------------------------------

        deadline = time.monotonic() + 120

        while (
            rclpy.ok()
            and node.plan is None
            and time.monotonic() < deadline
        ):

            # Process ROS callbacks.
            #
            # This allows the subscriber to receive the plan.
            rclpy.spin_once(
                node,
                timeout_sec=0.2
            )


        # If no plan arrived within 120 seconds, stop.
        if node.plan is None:
            raise RuntimeError(
                "No empty-board MTC solution received"
            )


        # -----------------------------------------------------
        # 5. Extract all motion trajectories from the MTC plan.
        #
        # node.plan.trajectory contains the trajectory generated
        # for every MTC stage.
        # -----------------------------------------------------

        motions = node.plan.trajectory


        # -----------------------------------------------------
        # 6. Make sure there are no MultiDOF trajectories.
        #
        # This robot is controlled only through its seven
        # revolute joints.
        #
        # Therefore we only expect normal JointTrajectory data.
        # -----------------------------------------------------

        if any(
            motion.multi_dof_joint_trajectory.points
            for motion in motions
        ):
            raise ValueError(
                "Unexpected multi-DOF motion"
            )


        # -----------------------------------------------------
        # 7. Connect to the planner's parameter service.
        #
        # We want to ask:
        #
        # peg_clearance
        # initial_pose
        #
        # from:
        #
        # /small_ring_transfer/get_parameters
        # -----------------------------------------------------

        parameter_client = service(
            node,
            GetParameters,
            "/small_ring_transfer/get_parameters"
        )


        # Create the parameter request.
        request = GetParameters.Request(
            names=[
                "peg_clearance",
                "initial_pose"
            ]
        )


        # Call the service and obtain the parameter values.
        values = call(
            node,
            parameter_client,
            request
        ).values


        # -----------------------------------------------------
        # 8. Validate the returned parameters.
        #
        # Expected:
        #
        # peg_clearance -> double
        # initial_pose  -> string
        # -----------------------------------------------------

        if (
            len(values) != 2
            or values[0].type
            != ParameterType.PARAMETER_DOUBLE
            or values[1].type
            != ParameterType.PARAMETER_STRING
        ):

            raise ValueError(
                "MTC planner did not report clearance "
                "and named pose settings"
            )


        # Extract the initial pose name.
        #
        # Example:
        #
        # "Initial_state"
        #
        initial_pose = values[1].string_value


        # -----------------------------------------------------
        # 9. Determine what each trajectory corresponds to.
        #
        # Example stage order:
        #
        # transfer 1 - approach
        # transfer 1 - descend
        # transfer 1 - lift
        # ...
        #
        # stage_order() returns these labels in the same order
        # as the trajectories stored in motions.
        # -----------------------------------------------------

        order = stage_order(
            len(motions),
            initial_pose
        )


        # -----------------------------------------------------
        # 10. Read the start joint state used by MoveIt.
        #
        # trajectory_start contains the complete robot state
        # from which the MTC solution starts.
        # -----------------------------------------------------

        start = node.plan.trajectory_start.joint_state


        # Convert:
        #
        # joint names:
        # [joint1, joint2, ...]
        #
        # positions:
        # [0.2, -0.5, ...]
        #
        # into:
        #
        # {
        #   "joint1": 0.2,
        #   "joint2": -0.5,
        #   ...
        # }
        # -----------------------------------------------------

        angles = dict(
            zip(
                start.name,
                start.position
            )
        )


        # -----------------------------------------------------
        # 11. Build the final JSON document.
        # -----------------------------------------------------

        document = {

            # Format version of this saved file.
            "schema_version": 1,

            # What kind of plan this file contains.
            "kind": "empty_board_mtc",

            # Robot model reported by MoveIt.
            "robot_model": node.plan.model_id,

            # Extra horizontal clearance around the pegs.
            "peg_clearance_m":
                values[0].double_value,

            # Optional named pose placed before the puzzle moves.
            "initial_pose":
                initial_pose,

            # Hash representing the planning scene.
            #
            # This lets us later verify that the trajectory
            # was generated for the expected scene.
            "scene_sha256":
                scene_digest(node),

            # Starting positions of the seven robot joints.
            #
            # They are saved in the exact order defined
            # by JOINT_NAMES.
            "start_positions_rad": [
                angles[name]
                for name in JOINT_NAMES
            ],


            # -------------------------------------------------
            # Store every MTC stage.
            #
            # zip(order, motions) connects:
            #
            # stage description
            #
            # with
            #
            # its corresponding trajectory.
            # -------------------------------------------------

            "stages": [

                {
                    # Which Hanoi transfer this belongs to.
                    "transfer": transfer,

                    # Stage name:
                    #
                    # approach
                    # descend
                    # lift
                    # carry
                    # lower
                    # retreat
                    #
                    "stage": stage,


                    # Convert the complete ROS JointTrajectory
                    # message into a normal dictionary.
                    #
                    # IMPORTANT:
                    #
                    # This preserves ALL trajectory points.
                    #
                    # No 5-degree reduction happens here.
                    "trajectory":
                        message_to_ordereddict(
                            motion.joint_trajectory
                        ),
                }

                for (transfer, stage), motion
                in zip(order, motions)
            ],
        }


        # -----------------------------------------------------
        # 12. Validate that the stages appear in the correct
        # expected order.
        # -----------------------------------------------------

        ordered_stages(
            document,
            "empty_board_mtc"
        )


        # -----------------------------------------------------
        # 13. Save the complete document as JSON.
        # -----------------------------------------------------

        write_json(
            args.output,
            document
        )


        # Print confirmation.
        print(
            f"Saved all {len(motions)} "
            f"full-resolution MTC stages "
            f"to {args.output}"
        )

        return 0


    # ---------------------------------------------------------
    # Handle expected errors cleanly.
    # ---------------------------------------------------------

    except (
        KeyError,
        OSError,
        RuntimeError,
        ValueError
    ) as error:

        print(
            f"MTC export failed: {error}"
        )

        return 1


    finally:

        # -----------------------------------------------------
        # Always clean up the ROS node.
        # -----------------------------------------------------

        node.destroy_node()


        # Shut down ROS only if it is still running.
        if rclpy.ok():
            rclpy.shutdown()


# -------------------------------------------------------------
# Run main() only when this file is executed directly.
#
# raise SystemExit(...) makes the program return:
#
# 0 -> success
# 1 -> failure
# -------------------------------------------------------------

if __name__ == "__main__":
    raise SystemExit(main())