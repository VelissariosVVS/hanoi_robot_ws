import os

import rclpy

from geometry_msgs.msg import Pose

from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState

from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory


PLANNING_GROUP = "arm"
TIP_LINK = "joint7"

TEST_X_VALUES = [
    0.15,
    0.20,
    0.25,
    0.30,
    0.35,
    0.40,
]

TEST_Y = -0.15
TEST_Z = 0.25

# Number of different IK seeds per Cartesian point
MAX_SEEDS = 50


def main(args=None):

    rclpy.init(args=args)

    logger = rclpy.logging.get_logger(
        "workspace_test"
    )

    # =====================================================
    # MoveIt configuration
    # =====================================================

    moveit_config_share = (
        get_package_share_directory(
            "hanoi_moveit_config"
        )
    )

    moveit_cpp_config = os.path.join(
        moveit_config_share,
        "config",
        "moveit_cpp.yaml"
    )

    moveit_config = (
        MoveItConfigsBuilder(
            robot_name="myarm_300_pi",
            package_name="hanoi_moveit_config"
        )
        .planning_pipelines(
            pipelines=["ompl"],
            default_planning_pipeline="ompl"
        )
        .moveit_cpp(
            file_path=moveit_cpp_config
        )
        .to_moveit_configs()
        .to_dict()
    )

    robot = MoveItPy(
        node_name="workspace_test_moveit_py",
        config_dict=moveit_config
    )

    robot_model = robot.get_robot_model()

    planning_scene_monitor = (
        robot.get_planning_scene_monitor()
    )

    logger.info(
        "======================================="
    )
    logger.info(
        "MULTI-SEED WORKSPACE TEST"
    )
    logger.info(
        f"Fixed y={TEST_Y:.3f}, z={TEST_Z:.3f}"
    )
    logger.info(
        f"Seeds per point: {MAX_SEEDS}"
    )
    logger.info(
        "======================================="
    )

    # =====================================================
    # Test every X position
    # =====================================================

    for x in TEST_X_VALUES:

        pose = Pose()

        pose.position.x = x
        pose.position.y = TEST_Y
        pose.position.z = TEST_Z

        # position_only_ik is enabled
        pose.orientation.x = 0.0
        pose.orientation.y = 0.0
        pose.orientation.z = 0.0
        pose.orientation.w = 1.0

        ik_solutions = 0
        collision_solutions = 0
        collision_free_solutions = 0

        # -------------------------------------------------
        # Try several different seeds
        # -------------------------------------------------

        for attempt in range(MAX_SEEDS):

            with (
                planning_scene_monitor.read_only()
                as scene
            ):

                state = RobotState(
                    robot_model
                )

                # =========================================
                # Seed 0:
                # actual current robot state
                #
                # Seeds 1..49:
                # random robot configurations
                # =========================================

                if attempt == 0:

                    current_positions = (
                        scene.current_state
                        .get_joint_group_positions(
                            PLANNING_GROUP
                        )
                    )

                    state.set_joint_group_positions(
                        PLANNING_GROUP,
                        current_positions
                    )

                else:

                    state.set_to_random_positions()

                state.update()

                # =========================================
                # IK
                # =========================================

                ik_success = state.set_from_ik(
                    PLANNING_GROUP,
                    pose,
                    TIP_LINK
                )

                if not ik_success:
                    continue

                ik_solutions += 1

                state.update()

                # =========================================
                # Collision check
                # =========================================

                in_collision = (
                    scene.is_state_colliding(
                        robot_state=state,
                        joint_model_group_name=(
                            PLANNING_GROUP
                        ),
                        verbose=False
                    )
                )

                if in_collision:

                    collision_solutions += 1

                else:

                    collision_free_solutions += 1

        # =================================================
        # Report result
        # =================================================

        if collision_free_solutions > 0:

            logger.info(
                f"x={x:.2f} m -> "
                f"COLLISION-FREE "
                f"({collision_free_solutions} valid / "
                f"{ik_solutions} IK solutions)"
            )

        elif ik_solutions > 0:

            logger.warning(
                f"x={x:.2f} m -> "
                f"IK EXISTS BUT ALL COLLIDE "
                f"({ik_solutions} IK solutions)"
            )

        else:

            logger.error(
                f"x={x:.2f} m -> "
                "NO IK SOLUTION FROM ANY SEED"
            )

    logger.info(
        "======================================="
    )
    logger.info(
        "Workspace test finished."
    )
    logger.info(
        "======================================="
    )

    rclpy.shutdown()


if __name__ == "__main__":
    main()
