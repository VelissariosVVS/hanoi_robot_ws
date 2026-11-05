import os

import rclpy

from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState

from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import (
    get_package_share_directory,
)

from hanoi_manipulation.scene_geometry import (
    create_initial_environment,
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
# Configuration
# =========================================================

PLANNING_GROUP = "arm"
TIP_LINK = "tool0"

MAX_IK_ATTEMPTS = 300
MAX_PLANNING_CANDIDATES = 10


# =========================================================
# Full-scene full-pose planning test
# =========================================================

class FullScenePosePlanTest:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "full_scene_pose_plan_test"
        )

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

        self.robot = MoveItPy(
            node_name=(
                "full_scene_pose_plan_test_moveit_py"
            ),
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
            "Full-scene full-pose "
            "planning test initialized."
        )

    # =====================================================
    # Load Hanoi environment
    # =====================================================

    def load_hanoi_environment(self):

        self.logger.info(
            "Loading Hanoi collision environment..."
        )

        collision_objects = (
            create_initial_environment()
        )

        with (
            self.planning_scene_monitor.read_write()
            as scene
        ):

            scene.remove_all_collision_objects()

            for collision_object in collision_objects:

                scene.apply_collision_object(
                    collision_object
                )

                self.logger.info(
                    f"Applied collision object: "
                    f"{collision_object.id}"
                )

            scene.current_state.update()

            scene_msg = (
                scene.planning_scene_message
            )

            object_ids = [
                collision_object.id
                for collision_object
                in scene_msg.world.collision_objects
            ]

        self.logger.info(
            "Planning Scene object IDs:"
        )

        for object_id in object_ids:

            self.logger.info(
                f"  - {object_id}"
            )

        expected_ids = {
            "table",
            "peg_1",
            "peg_2",
            "peg_3",
            "disk_1",
            "disk_2",
            "disk_3",
        }

        actual_ids = set(
            object_ids
        )

        missing_ids = (
            expected_ids
            - actual_ids
        )

        if missing_ids:

            self.logger.error(
                "Planning Scene is missing "
                "collision objects:"
            )

            for object_id in sorted(
                missing_ids
            ):

                self.logger.error(
                    f"  - {object_id}"
                )

            return False

        self.logger.info(
            "Complete Hanoi collision "
            "environment loaded successfully."
        )

        return True

    # =====================================================
    # Disk 3 pregrasp target
    # =====================================================

    def get_disk3_pregrasp_pose(self):

        disk_transforms = (
            get_initial_disk_transforms()
        )

        T_base_disk3 = (
            disk_transforms["disk_3"]
        )

        T_base_pregrasp = (
            get_pregrasp_pose(
                T_base_disk3,
                "disk_3",
            )
        )

        return transform_to_pose(
            T_base_pregrasp
        )

    # =====================================================
    # Validate trajectory
    # =====================================================

    def validate_trajectory(
        self,
        trajectory,
    ):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "POST-PLAN TRAJECTORY VALIDATION"
        )

        self.logger.info(
            "======================================"
        )

        waypoint_count = len(
            trajectory
        )

        self.logger.info(
            f"Trajectory waypoints: "
            f"{waypoint_count}"
        )

        if waypoint_count == 0:

            self.logger.error(
                "Trajectory contains no waypoints."
            )

            return False

        # =================================================
        # Complete path validity check
        # =================================================

        invalid_indices = []

        with (
            self.planning_scene_monitor.read_only()
            as scene
        ):

            path_valid = (
                scene.is_path_valid(
                    trajectory,
                    PLANNING_GROUP,
                    False,
                    invalid_indices,
                )
            )

        if path_valid:

            self.logger.info(
                "PlanningScene.is_path_valid(): "
                "VALID"
            )

        else:

            self.logger.error(
                "PlanningScene.is_path_valid(): "
                "INVALID"
            )

            if invalid_indices:

                self.logger.error(
                    "Invalid path indices: "
                    + ", ".join(
                        str(index)
                        for index
                        in invalid_indices
                    )
                )

        # =================================================
        # Waypoint-by-waypoint collision check
        # =================================================

        invalid_waypoints = []

        with (
            self.planning_scene_monitor.read_only()
            as scene
        ):

            for index in range(
                waypoint_count
            ):

                waypoint = (
                    trajectory[index]
                )

                waypoint.update()

                in_collision = (
                    scene.is_state_colliding(
                        robot_state=waypoint,
                        joint_model_group_name=(
                            PLANNING_GROUP
                        ),
                        verbose=False,
                    )
                )

                if in_collision:

                    invalid_waypoints.append(
                        index
                    )

                    self.logger.error(
                        f"Collision detected at "
                        f"trajectory waypoint "
                        f"{index}."
                    )

                    scene.is_state_colliding(
                        robot_state=waypoint,
                        joint_model_group_name=(
                            PLANNING_GROUP
                        ),
                        verbose=True,
                    )

        if invalid_waypoints:

            self.logger.error(
                "Collision waypoint indices: "
                + ", ".join(
                    str(index)
                    for index
                    in invalid_waypoints
                )
            )

        else:

            self.logger.info(
                "Every stored trajectory waypoint "
                "is collision-free."
            )

        # =================================================
        # Final decision
        # =================================================

        trajectory_valid = (
            path_valid
            and not invalid_waypoints
        )

        if trajectory_valid:

            self.logger.info(
                "======================================"
            )

            self.logger.info(
                "TRAJECTORY VALIDATION PASSED"
            )

            self.logger.info(
                "======================================"
            )

        else:

            self.logger.error(
                "======================================"
            )

            self.logger.error(
                "TRAJECTORY VALIDATION FAILED"
            )

            self.logger.error(
                "======================================"
            )

        return trajectory_valid

    # =====================================================
    # Full-pose IK + planning
    # =====================================================

    def plan_pregrasp(self):

        pregrasp_pose = (
            self.get_disk3_pregrasp_pose()
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "FULL SCENE + FULL 6-DOF "
            "PREGRASP TEST"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Target position:"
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
            "Target quaternion:"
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

        ik_solutions = 0
        collision_rejections = 0
        collision_free_candidates = 0
        trajectory_rejections = 0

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

                else:

                    goal_state.set_to_random_positions()

                goal_state.update()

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

            collision_free_candidates += 1

            self.logger.info(
                f"Collision-free candidate "
                f"{collision_free_candidates} "
                f"found on IK attempt "
                f"{attempt}."
            )

            self.arm.set_start_state_to_current_state()

            self.arm.set_goal_state(
                robot_state=goal_state
            )

            self.logger.info(
                f"Trying OMPL with candidate "
                f"{collision_free_candidates}..."
            )

            plan_result = (
                self.arm.plan()
            )

            if not plan_result:

                self.logger.warning(
                    f"Planning failed for "
                    f"candidate "
                    f"{collision_free_candidates}."
                )

                if (
                    collision_free_candidates
                    >= MAX_PLANNING_CANDIDATES
                ):

                    break

                continue

            trajectory = (
                plan_result.trajectory
            )

            trajectory_valid = (
                self.validate_trajectory(
                    trajectory
                )
            )

            if not trajectory_valid:

                trajectory_rejections += 1

                self.logger.warning(
                    "OMPL returned a trajectory, "
                    "but post-plan validation "
                    "rejected it."
                )

                if (
                    collision_free_candidates
                    >= MAX_PLANNING_CANDIDATES
                ):

                    break

                continue

            self.logger.info(
                "======================================"
            )

            self.logger.info(
                "FULL-SCENE FULL-POSE PLAN ACCEPTED"
            )

            self.logger.info(
                "======================================"
            )

            self.logger.info(
                f"IK attempts used: "
                f"{attempt}"
            )

            self.logger.info(
                f"IK solutions: "
                f"{ik_solutions}"
            )

            self.logger.info(
                f"Goal collision rejections: "
                f"{collision_rejections}"
            )

            self.logger.info(
                f"Collision-free IK candidates: "
                f"{collision_free_candidates}"
            )

            self.logger.info(
                f"Trajectory validation "
                f"rejections: "
                f"{trajectory_rejections}"
            )

            self.logger.info(
                f"Accepted trajectory "
                f"waypoints: "
                f"{len(trajectory)}"
            )

            self.logger.info(
                "Trajectory was NOT executed."
            )

            self.logger.info(
                "Robot should remain stationary."
            )

            return True

        self.logger.error(
            "======================================"
        )

        self.logger.error(
            "NO VALIDATED FULL-SCENE "
            "FULL-POSE PLAN FOUND"
        )

        self.logger.error(
            "======================================"
        )

        self.logger.error(
            f"IK solutions: "
            f"{ik_solutions}"
        )

        self.logger.error(
            f"Goal collision rejections: "
            f"{collision_rejections}"
        )

        self.logger.error(
            f"Collision-free IK candidates: "
            f"{collision_free_candidates}"
        )

        self.logger.error(
            f"Trajectory validation "
            f"rejections: "
            f"{trajectory_rejections}"
        )

        return False

    # =====================================================
    # Run complete test
    # =====================================================

    def run(self):

        scene_loaded = (
            self.load_hanoi_environment()
        )

        if not scene_loaded:

            self.logger.error(
                "Aborting because the "
                "Planning Scene is incomplete."
            )

            return False

        return self.plan_pregrasp()


# =========================================================
# Main
# =========================================================

def main(args=None):

    rclpy.init(
        args=args
    )

    test = FullScenePosePlanTest()

    test.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
