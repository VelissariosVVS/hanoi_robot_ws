import copy
import os

import rclpy

from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState

from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
)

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
    get_grasp_pose,
    get_retreat_pose,
    get_lift_pose,
)

from hanoi_manipulation.pose_utils import (
    transform_to_pose,
)


# =========================================================
# Configuration
# =========================================================

PLANNING_GROUP = "arm"
TIP_LINK = "tool0"

DISK_NAME = "disk_3"

MAX_IK_ATTEMPTS = 300
MAX_PLANNING_CANDIDATES = 10


# =========================================================
# Offline single-pick planner
# =========================================================

class OfflineSinglePickTest:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "offline_single_pick_test"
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
                "offline_single_pick_test_moveit_py"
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
            "Offline single-pick planner initialized."
        )

    # =====================================================
    # Planning Scene
    # =====================================================

    def load_hanoi_environment(self):

        self.logger.info(
            "Loading complete Hanoi environment..."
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

            object_ids = {
                collision_object.id
                for collision_object
                in scene_msg.world.collision_objects
            }

        expected_ids = {
            "table",
            "peg_1",
            "peg_2",
            "peg_3",
            "disk_1",
            "disk_2",
            "disk_3",
        }

        missing_ids = (
            expected_ids
            - object_ids
        )

        if missing_ids:

            self.logger.error(
                "Planning Scene is incomplete."
            )

            for object_id in sorted(
                missing_ids
            ):

                self.logger.error(
                    f"Missing: {object_id}"
                )

            return False

        self.logger.info(
            "Complete Hanoi environment loaded."
        )

        return True

    # =====================================================
    # Initial virtual RobotState
    # =====================================================

    def get_initial_virtual_state(self):

        with (
            self.planning_scene_monitor.read_only()
            as scene
        ):

            scene.current_state.update()

            virtual_state = copy.deepcopy(
                scene.current_state
            )

        virtual_state.update()

        self.logger.info(
            "Initial virtual RobotState captured."
        )

        return virtual_state

    # =====================================================
    # Trajectory validation
    # =====================================================

    def validate_trajectory(
        self,
        trajectory,
        label,
    ):

        waypoint_count = len(
            trajectory
        )

        self.logger.info(
            f"Validating trajectory for "
            f"{label}: "
            f"{waypoint_count} waypoints."
        )

        if waypoint_count == 0:

            self.logger.error(
                f"{label}: empty trajectory."
            )

            return False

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

        if not path_valid:

            self.logger.error(
                f"{label}: "
                "PlanningScene.is_path_valid() "
                "returned INVALID."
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

            return False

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
                        f"{label}: collision at "
                        f"waypoint {index}."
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
                f"{label}: trajectory rejected."
            )

            return False

        self.logger.info(
            f"{label}: "
            "trajectory validation PASSED."
        )

        return True

    # =====================================================
    # Extract final virtual state
    # =====================================================

    def get_terminal_state(
        self,
        trajectory,
    ):

        waypoint_count = len(
            trajectory
        )

        if waypoint_count == 0:

            raise RuntimeError(
                "Cannot extract terminal state "
                "from an empty trajectory."
            )

        terminal_state = copy.deepcopy(
            trajectory[
                waypoint_count - 1
            ]
        )

        terminal_state.update()

        return terminal_state

    # =====================================================
    # Plan one full-pose segment
    # =====================================================

    def plan_segment(
        self,
        start_state,
        target_transform,
        label,
    ):

        target_pose = transform_to_pose(
            target_transform
        )

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"PLANNING SEGMENT: {label}"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Target position:"
        )

        self.logger.info(
            f"  x = "
            f"{target_pose.position.x:.4f}"
        )

        self.logger.info(
            f"  y = "
            f"{target_pose.position.y:.4f}"
        )

        self.logger.info(
            f"  z = "
            f"{target_pose.position.z:.4f}"
        )

        ik_solutions = 0
        collision_rejections = 0
        planning_candidates = 0
        trajectory_rejections = 0

        for attempt in range(
            1,
            MAX_IK_ATTEMPTS + 1,
        ):

            goal_state = copy.deepcopy(
                start_state
            )

            if attempt > 1:

                goal_state.set_to_random_positions()

            goal_state.update()

            ik_success = (
                goal_state.set_from_ik(
                    PLANNING_GROUP,
                    target_pose,
                    TIP_LINK,
                )
            )

            if not ik_success:
                continue

            ik_solutions += 1

            goal_state.update()

            with (
                self.planning_scene_monitor.read_only()
                as scene
            ):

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

            planning_candidates += 1

            self.logger.info(
                f"{label}: collision-free IK "
                f"candidate {planning_candidates} "
                f"found on attempt {attempt}."
            )

            self.arm.set_start_state(
                robot_state=start_state
            )

            self.arm.set_goal_state(
                robot_state=goal_state
            )

            self.logger.info(
                f"{label}: trying OMPL with "
                f"candidate {planning_candidates}..."
            )

            plan_result = (
                self.arm.plan()
            )

            if not plan_result:

                self.logger.warning(
                    f"{label}: OMPL failed for "
                    f"candidate "
                    f"{planning_candidates}."
                )

                if (
                    planning_candidates
                    >= MAX_PLANNING_CANDIDATES
                ):

                    break

                continue

            trajectory = (
                plan_result.trajectory
            )

            trajectory_valid = (
                self.validate_trajectory(
                    trajectory,
                    label,
                )
            )

            if not trajectory_valid:

                trajectory_rejections += 1

                if (
                    planning_candidates
                    >= MAX_PLANNING_CANDIDATES
                ):

                    break

                continue

            terminal_state = (
                self.get_terminal_state(
                    trajectory
                )
            )

            self.logger.info(
                f"{label}: segment ACCEPTED."
            )

            self.logger.info(
                f"{label}: "
                f"{attempt} IK attempts, "
                f"{ik_solutions} IK solutions, "
                f"{collision_rejections} "
                f"collision rejections, "
                f"{planning_candidates} "
                f"planning candidates, "
                f"{trajectory_rejections} "
                f"trajectory rejections."
            )

            return (
                trajectory,
                terminal_state,
            )

        self.logger.error(
            f"{label}: "
            "NO VALID VIRTUAL PLAN FOUND."
        )

        self.logger.error(
            f"{label}: "
            f"{ik_solutions} IK solutions, "
            f"{collision_rejections} "
            f"collision rejections, "
            f"{planning_candidates} "
            f"planning candidates, "
            f"{trajectory_rejections} "
            f"trajectory rejections."
        )

        return (
            None,
            None,
        )

    # =====================================================
    # Virtual ATTACH
    # =====================================================

    def virtual_attach(
        self,
        disk_name,
        grasp_state,
    ):

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"VIRTUAL ATTACH: {disk_name}"
        )

        self.logger.info(
            "======================================"
        )

        attached_object = (
            AttachedCollisionObject()
        )

        attached_object.link_name = (
            TIP_LINK
        )

        attached_object.object.id = (
            disk_name
        )

        attached_object.object.operation = (
            CollisionObject.ADD
        )

        attached_object.touch_links = [
            TIP_LINK
        ]

        with (
            self.planning_scene_monitor.read_write()
            as scene
        ):

            # ---------------------------------------------
            # IMPORTANT:
            #
            # PlanningScene.set_current_state() has
            # overloaded Python bindings for both
            # moveit_msgs/RobotState and MoveIt RobotState.
            #
            # In this environment the method call selected
            # the ROS-message overload incorrectly.
            #
            # The current_state property setter is bound
            # directly to the MoveIt RobotState overload,
            # so we use property assignment instead.
            # ---------------------------------------------

            scene.current_state = (
                grasp_state
            )

            scene.current_state.update()

            attached_object_success = (
                scene.process_attached_collision_object(
                    attached_object
                )
            )

            scene.current_state.update()

            attached_state = copy.deepcopy(
                scene.current_state
            )

            scene_msg = (
                scene.planning_scene_message
            )

            world_object_ids = {
                collision_object.id
                for collision_object
                in scene_msg.world.collision_objects
            }

            attached_object_ids = {
                attached.object.id
                for attached
                in (
                    scene_msg
                    .robot_state
                    .attached_collision_objects
                )
            }

            attached_state_collision = (
                scene.is_state_colliding(
                    robot_state=attached_state,
                    joint_model_group_name=(
                        PLANNING_GROUP
                    ),
                    verbose=False,
                )
            )

            if attached_state_collision:

                self.logger.error(
                    "Attached grasp state is "
                    "in collision."
                )

                scene.is_state_colliding(
                    robot_state=attached_state,
                    joint_model_group_name=(
                        PLANNING_GROUP
                    ),
                    verbose=True,
                )

        if not attached_object_success:

            self.logger.error(
                f"MoveIt rejected ATTACH for "
                f"{disk_name}."
            )

            return None

        if disk_name in world_object_ids:

            self.logger.error(
                f"{disk_name} is still present "
                "in the collision world "
                "after ATTACH."
            )

            return None

        if disk_name not in attached_object_ids:

            self.logger.error(
                f"{disk_name} was not found "
                "in attached collision objects."
            )

            return None

        if attached_state_collision:

            self.logger.error(
                "Virtual ATTACH produced an "
                "invalid collision state."
            )

            return None

        self.logger.info(
            f"{disk_name} removed from world."
        )

        self.logger.info(
            f"{disk_name} is attached to "
            f"{TIP_LINK}."
        )

        self.logger.info(
            "Virtual ATTACH validated."
        )

        return attached_state

    # =====================================================
    # Complete offline single pick
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "OFFLINE SINGLE-PICK TEST"
        )

        self.logger.info(
            "NO TRAJECTORY WILL BE EXECUTED"
        )

        self.logger.info(
            "======================================"
        )

        if not self.load_hanoi_environment():

            self.logger.error(
                "Environment loading failed."
            )

            return False

        state_0 = (
            self.get_initial_virtual_state()
        )

        disk_transforms = (
            get_initial_disk_transforms()
        )

        T_base_disk = (
            disk_transforms[
                DISK_NAME
            ]
        )

        T_pregrasp = (
            get_pregrasp_pose(
                T_base_disk,
                DISK_NAME,
            )
        )

        T_grasp = (
            get_grasp_pose(
                T_base_disk,
                DISK_NAME,
            )
        )

        T_retreat = (
            get_retreat_pose(
                T_base_disk,
                DISK_NAME,
            )
        )

        T_lift = (
            get_lift_pose(
                T_base_disk,
                DISK_NAME,
            )
        )

        # =================================================
        # S0 -> S1 : PREGRASP
        # =================================================

        (
            pregrasp_trajectory,
            state_1,
        ) = self.plan_segment(
            start_state=state_0,
            target_transform=T_pregrasp,
            label="PREGRASP",
        )

        if pregrasp_trajectory is None:

            self.logger.error(
                "Offline single-pick failed "
                "at PREGRASP."
            )

            return False

        # =================================================
        # S1 -> S2 : GRASP
        # =================================================

        (
            grasp_trajectory,
            state_2,
        ) = self.plan_segment(
            start_state=state_1,
            target_transform=T_grasp,
            label="GRASP",
        )

        if grasp_trajectory is None:

            self.logger.error(
                "Offline single-pick failed "
                "at GRASP."
            )

            return False

        # =================================================
        # S2 -> S2' : ATTACH
        # =================================================

        state_2_attached = (
            self.virtual_attach(
                DISK_NAME,
                state_2,
            )
        )

        if state_2_attached is None:

            self.logger.error(
                "Offline single-pick failed "
                "at ATTACH."
            )

            return False

        # =================================================
        # S2' -> S3 : RETREAT
        # =================================================

        (
            retreat_trajectory,
            state_3,
        ) = self.plan_segment(
            start_state=state_2_attached,
            target_transform=T_retreat,
            label="RETREAT",
        )

        if retreat_trajectory is None:

            self.logger.error(
                "Offline single-pick failed "
                "at RETREAT."
            )

            return False

        # =================================================
        # S3 -> S4 : LIFT
        # =================================================

        (
            lift_trajectory,
            state_4,
        ) = self.plan_segment(
            start_state=state_3,
            target_transform=T_lift,
            label="LIFT",
        )

        if lift_trajectory is None:

            self.logger.error(
                "Offline single-pick failed "
                "at LIFT."
            )

            return False

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "OFFLINE SINGLE-PICK PLAN COMPLETE"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Validated sequence:"
        )

        self.logger.info(
            "S0 -> PREGRASP -> "
            "GRASP -> ATTACH -> "
            "RETREAT -> LIFT"
        )

        self.logger.info(
            "All motion segments were planned "
            "from virtual predecessor states."
        )

        self.logger.info(
            "No trajectory was executed."
        )

        self.logger.info(
            "The physical/mock robot should "
            "still be at its original state."
        )

        self.logger.info(
            "======================================"
        )

        return True


# =========================================================
# Main
# =========================================================

def main(args=None):

    rclpy.init(
        args=args
    )

    planner = (
        OfflineSinglePickTest()
    )

    planner.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
