#!/usr/bin/env python3

import math
import time

import rclcpp

from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from std_msgs.msg import Header

from moveit.task_constructor import core, stages


def main():
    rclcpp.init()

    node = rclcpp.Node("mtc_pregrasp_python_test")

    print("Creating Python MTC PREGRASP test...")

    # ---------------------------------------------------------
    # Robot / MoveIt names
    # ---------------------------------------------------------

    arm_group = "arm"
    tool_frame = "tool0"
    base_frame = "base"

    # ---------------------------------------------------------
    # Create the MTC task and load the MoveIt robot model
    # ---------------------------------------------------------

    task = core.Task()
    task.name = "myArm Python PREGRASP test"

    task.loadRobotModel(node)

    # ---------------------------------------------------------
    # Stage 1: CurrentState
    #
    # After adding the stage to the task, ownership of the
    # underlying C++ object belongs to the Task.
    #
    # Therefore, when another stage needs to monitor it,
    # we retrieve it again through:
    #
    #     task["current state"]
    #
    # instead of reusing the old Python variable.
    # ---------------------------------------------------------

    current_state = stages.CurrentState("current state")
    task.add(current_state)

    # ---------------------------------------------------------
    # Stage 2: Connect
    #
    # This stage attempts to connect the current robot state
    # with one of the IK states generated for PREGRASP.
    # ---------------------------------------------------------

    pipeline = core.PipelinePlanner(
        node,
        "ompl",
        "RRTConnectkConfigDefault",
    )

    connect = stages.Connect(
        "connect current state to PREGRASP",
        [(arm_group, pipeline)],
    )

    connect.timeout = 10.0

    task.add(connect)

    # ---------------------------------------------------------
    # PREGRASP pose
    #
    # Position:
    #   x = 0.160
    #   y = -0.150
    #   z = 0.075
    #
    # Orientation:
    #   Ry(+90 degrees)
    # ---------------------------------------------------------

    half_angle = math.pi / 4.0

    pregrasp_pose = PoseStamped(
        header=Header(frame_id=base_frame),
        pose=Pose(
            position=Point(
                x=0.160,
                y=-0.150,
                z=0.075,
            ),
            orientation=Quaternion(
                x=0.0,
                y=math.sin(half_angle),
                z=0.0,
                w=math.cos(half_angle),
            ),
        ),
    )

    print("PREGRASP target:")
    print(f"  frame = {base_frame}")
    print(f"  x = {pregrasp_pose.pose.position.x:.4f}")
    print(f"  y = {pregrasp_pose.pose.position.y:.4f}")
    print(f"  z = {pregrasp_pose.pose.position.z:.4f}")

    # ---------------------------------------------------------
    # Stage 3a: GeneratePose
    #
    # This generates our single Cartesian PREGRASP candidate.
    #
    # IMPORTANT:
    #
    # We retrieve CurrentState from the Task because Task owns
    # the C++ stage after task.add().
    # ---------------------------------------------------------

    generator = stages.GeneratePose(
        "generate PREGRASP pose"
    )

    generator.setMonitoredStage(
        task["current state"]
    )

    generator.pose = pregrasp_pose

    # ---------------------------------------------------------
    # Stage 3b: ComputeIK
    #
    # ComputeIK wraps GeneratePose and converts the Cartesian
    # target into possible joint configurations for the arm.
    # ---------------------------------------------------------

    compute_ik = stages.ComputeIK(
        "compute PREGRASP IK",
        generator,
    )

    compute_ik.group = arm_group

    compute_ik.ik_frame = PoseStamped(
        header=Header(frame_id=tool_frame)
    )

    compute_ik.max_ik_solutions = 20

    compute_ik.min_solution_distance = 0.1

    # Receive target_pose from the wrapped GeneratePose stage.
    compute_ik.properties.configureInitFrom(
        core.Stage.PropertyInitializerSource.INTERFACE,
        ["target_pose"],
    )

    task.add(compute_ik)

    # ---------------------------------------------------------
    # Plan
    # ---------------------------------------------------------

    print()
    print("Planning:")
    print("CurrentState")
    print("  -> Connect / OMPL")
    print("  -> GeneratePose(PREGRASP)")
    print("  -> ComputeIK")
    print()

    success = task.plan()

    if not success:
        print("MTC Python PREGRASP test FAILED.")

        del pipeline
        rclcpp.shutdown()
        return

    print("MTC Python PREGRASP test PASSED.")
    print(f"Number of complete solutions: {len(task.solutions)}")

    if task.solutions:
        task.publish(task.solutions[0])
        print("Published first complete MTC solution.")

    time.sleep(1.0)

    del pipeline

    rclcpp.shutdown()


if __name__ == "__main__":
    main()
