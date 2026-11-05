import os
import time

import rclpy

from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState

from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import (
    get_package_share_directory,
)

from hanoi_manipulation.task_geometry import (
    get_initial_disk_transforms,
)

from hanoi_manipulation.grasp_geometry import (
    get_pregrasp_pose,
)

from hanoi_manipulation.pose_utils import (
    transform_to_pose,
)


# =========================================================
# MoveIt configuration
# =========================================================

PLANNING_GROUP = "arm"
TIP_LINK = "tool0"

MAX_IK_ATTEMPTS = 200
MAX_PLANNING_CANDIDATES = 10


# =========================================================
# Full-pose planning test
# =========================================================

class FullPosePlanTest:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "full_pose_plan_test"
        )

        # =================================================
        # MoveIt configuration
        # =================================================

        moveit_config_share = (
            get_package_share_directory(
                "hanoi_moveit_config"
            )
        )

        moveit_cpp_config = os.path.join(
            moveit_config_share,
            "config",
            "moveit_cpp.yaml",
        )

        moveit_config = (
            MoveItConfigsBuilder(
                robot_name="myarm_300_pi",
                package_name="hanoi_moveit_config",
            )
            .planning_pipelines(
                pipelines=["ompl"],
                default_planning_pipeline="ompl",
            )
            .moveit_cpp(
                file_path=moveit_cpp_config
            )
            .to_moveit_configs()
            .to_dict()
        )

        # =================================================
        # MoveItPy
        # =================================================

        self.robot = MoveItPy(
            node_name="full_pose_plan_test_moveit_py",
            config_dict=moveit_config,
        )

        self.arm = (
            self.robot.get_planning_component(
                PLANNING_GROUP
            )
        )

        self.robot_model = (
            self.robot.get_robot_model()
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        self.logger.info(
            "Full-pose planning test initialized."
        )

    # =====================================================
    # Test disk_3 initial pregrasp pose
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "FULL 6-DOF PREGRASP PLANNING TEST"
        )

        self.logger.info(
            "======================================"
        )

        # =================================================
        # Get disk_3 full pose
        # =================================================

        disk_transforms = (
            get_initial_disk_transforms()
        )

        T_base_disk3 = (
            disk_transforms["disk_3"]
        )

        # =================================================
        # Compute full tool0 pregrasp transform
        # =================================================

        T_base_pregrasp = (
            get_pregrasp_pose(
                T_base_disk3,
                "disk_3",
            )
        )

        # =================================================
        # Convert matrix to ROS Pose
        # =================================================

        pregrasp_pose = (
            transform_to_pose(
                T_base_pregrasp
            )
        )

        self.logger.info(
            "Target full pose:"
        )

        self.logger.info(
            "Position:"
        )

        self.logger.info(
            f"  x = "
            f"{pregrasp_pose.position.x:.4f}"
        )

        self.logger.info(
            f"  y = "
            f"{pregrasp_pose.position.y:.4f}"
        )

        self.logger.info(
            f"  z = "
            f"{pregrasp_pose.position.z:.4f}"
        )

        self.logger.info(
            "Orientation quaternion:"
        )

        self.logger.info(
            f"  x = "
            f"{pregrasp_pose.orientation.x:.4f}"
        )

        self.logger.info(
            f"  y = "
            f"{pregrasp_pose.orientation.y:.4f}"
        )

        self.logger.info(
            f"  z = "
            f"{pregrasp_pose.orientation.z:.4f}"
        )

        self.logger.info(
            f"  w = "
            f"{pregrasp_pose.orientation.w:.4f}"
        )

        # =================================================
        # Search statistics
        # =================================================

        ik_solutions = 0
        collision_rejections = 0
        planning_candidates = 0

        # =================================================
        # Search full 6-DoF IK configurations
        # =================================================

        for attempt in range(
            1,
            MAX_IK_ATTEMPTS + 1,
        ):

            with (
                self.planning_scene_monitor.read_only()
                as scene
            ):

                goal_state = RobotState(
                    self.robot_model
                )

                # -----------------------------------------
                # First seed = current robot state
                # -----------------------------------------

                if attempt == 1:

                    current_positions = (
                        scene.current_state
                        .get_joint_group_positions(
                            PLANNING_GROUP
                        )
                    )

                    goal_state.set_joint_group_positions(
                        PLANNING_GROUP,
                        current_positions,
                    )

                # -----------------------------------------
                # Later seeds = random configurations
                # -----------------------------------------

                else:

                    goal_state.set_to_random_positions()

                goal_state.update()

                # -----------------------------------------
                # Full-pose IK
                #
                # IMPORTANT:
                # position_only_ik is now disabled.
                # -----------------------------------------

                ik_success = (
                    goal_state.set_from_ik(
                        PLANNING_GROUP,
                        pregrasp_pose,
                        TIP_LINK,
                    )
                )

                if not ik_success:
                    continue

                ik_solutions += 1

                goal_state.update()

                # -----------------------------------------
                # Collision check
                # -----------------------------------------

                in_collision = (
                    scene.is_state_colliding(
                        robot_state=goal_state,
                        joint_model_group_name=(
                            PLANNING_GROUP
                        ),
                        verbose=False,
                    )
                )

                if in_collision:

                    collision_rejections += 1
                    continue

            # =================================================
            # Collision-free full-pose IK candidate
            # =================================================

            planning_candidates += 1

            self.logger.info(
                f"Collision-free full-pose IK "
                f"candidate {planning_candidates} "
                f"found on attempt {attempt}."
            )

            # =================================================
            # Planning only
            # =================================================

            self.arm.set_start_state_to_current_state()

            self.arm.set_goal_state(
                robot_state=goal_state
            )

            self.logger.info(
                f"Trying OMPL planning with "
                f"candidate {planning_candidates}..."
            )

            plan_result = (
                self.arm.plan()
            )

            if not plan_result:

                self.logger.warning(
                    f"Planning failed for "
                    f"candidate {planning_candidates}."
                )

                if (
                    planning_candidates
                    >= MAX_PLANNING_CANDIDATES
                ):
                    break

                continue

            # =================================================
            # Success
            # =================================================

            self.logger.info(
                "======================================"
            )

            self.logger.info(
                "FULL-POSE PLAN FOUND"
            )

            self.logger.info(
                "======================================"
            )

            self.logger.info(
                f"IK attempts: {attempt}"
            )

            self.logger.info(
                f"IK solutions: {ik_solutions}"
            )

            self.logger.info(
                f"Collision rejections: "
                f"{collision_rejections}"
            )

            self.logger.info(
                f"Planning candidates: "
                f"{planning_candidates}"
            )

            self.logger.info(
                "IMPORTANT: trajectory was NOT executed."
            )

            self.logger.info(
                "Robot should remain stationary."
            )

            return True

        # =====================================================
        # Failure
        # =====================================================

        self.logger.error(
            "======================================"
        )

        self.logger.error(
            "NO FULL-POSE PLAN FOUND"
        )

        self.logger.error(
            "======================================"
        )

        self.logger.error(
            f"IK solutions: {ik_solutions}"
        )

        self.logger.error(
            f"Collision rejections: "
            f"{collision_rejections}"
        )

        self.logger.error(
            f"Planning candidates: "
            f"{planning_candidates}"
        )

        return False


# =========================================================
# Main
# =========================================================

def main(args=None):

    rclpy.init(
        args=args
    )

    test = FullPosePlanTest()

    test.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
