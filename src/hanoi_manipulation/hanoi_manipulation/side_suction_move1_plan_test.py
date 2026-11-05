import copy
import math
import os

import rclpy

from moveit.planning import MoveItPy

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
    create_disk_object,
)

from hanoi_manipulation.task_geometry import (
    TABLE_TOP_Z,
    PEG_X,
    PEG_Y,
    PEG_HEIGHT,
    DISK_HEIGHT,
    DISK_OUTER_RADIUS,
    get_disk_transform,
    translation_matrix,
    rotation_x,
    compose,
)

from hanoi_manipulation.pose_utils import (
    transform_to_pose,
)


# =========================================================
# MoveIt configuration
# =========================================================

PLANNING_GROUP = "arm"
TIP_LINK = "tool0"

MAX_IK_ATTEMPTS = 300
MAX_PLANNING_CANDIDATES = 10


# =========================================================
# Move 1
# =========================================================

DISK_NAME = "disk_3"

SOURCE_PEG = "peg_1"
SOURCE_LEVEL = 2

DESTINATION_PEG = "peg_3"
DESTINATION_LEVEL = 0


# =========================================================
# Side-suction manipulation parameters
# =========================================================

PREGRASP_DISTANCE = 0.050

POSTPLACE_RETREAT_DISTANCE = 0.050

TRANSFER_CLEARANCE = 0.020


# =========================================================
# Derived safe transfer height
# =========================================================
#
# The attached disk must be completely above the peg.
#
# peg top:
#
#     TABLE_TOP_Z + PEG_HEIGHT
#
# disk centre must therefore be above:
#
#     peg top
#     + half disk height
#     + clearance
#
# Because side suction contacts the disk at its centre
# height, tool0 z is equal to disk-centre z.
# =========================================================

PEG_TOP_Z = (
    TABLE_TOP_Z
    + PEG_HEIGHT
)

SAFE_DISK_CENTER_Z = (
    PEG_TOP_Z
    + DISK_HEIGHT / 2.0
    + TRANSFER_CLEARANCE
)


# =========================================================
# Side-suction orientation
# =========================================================
#
# tool0 lies along local +X of the suction assembly.
#
# RPY = (180 deg, 0 deg, 0 deg)
#
# Local +X remains aligned with base +X.
#
# Therefore the robot approaches the disk from its
# negative-X side and the suction axis points toward
# the disk centre.
# =========================================================

SIDE_SUCTION_ROTATION = rotation_x(
    math.pi
)


# =========================================================
# Task-pose helpers
# =========================================================

def get_side_suction_grasp_pose(
    disk_name,
    peg_name,
    level,
):
    """
    Side-suction contact pose.

    tool0 is placed exactly on the negative-X outer
    surface of the disk.
    """

    T_base_disk = get_disk_transform(
        disk_name=disk_name,
        peg_name=peg_name,
        level=level,
    )

    radius = DISK_OUTER_RADIUS[
        disk_name
    ]

    T_disk_tool = compose(
        translation_matrix(
            -radius,
            0.0,
            0.0,
        ),
        SIDE_SUCTION_ROTATION,
    )

    return compose(
        T_base_disk,
        T_disk_tool,
    )


def get_side_suction_pregrasp_pose(
    disk_name,
    peg_name,
    level,
):
    """
    Pregrasp lies PREGRASP_DISTANCE farther away
    from the disk along base -X.
    """

    T_base_disk = get_disk_transform(
        disk_name=disk_name,
        peg_name=peg_name,
        level=level,
    )

    radius = DISK_OUTER_RADIUS[
        disk_name
    ]

    T_disk_tool = compose(
        translation_matrix(
            -(
                radius
                + PREGRASP_DISTANCE
            ),
            0.0,
            0.0,
        ),
        SIDE_SUCTION_ROTATION,
    )

    return compose(
        T_base_disk,
        T_disk_tool,
    )


def get_safe_lift_pose(
    disk_name,
    peg_name,
):
    """
    Safe pose above a peg.

    IMPORTANT:

    x and y correspond to the side-suction CONTACT pose.

    Only z changes relative to the grasp pose.

    Therefore the first motion after ATTACH is a
    vertical lift target, not a lateral retreat target.
    """

    radius = DISK_OUTER_RADIUS[
        disk_name
    ]

    contact_x = (
        PEG_X
        - radius
    )

    contact_y = PEG_Y[
        peg_name
    ]

    return compose(
        translation_matrix(
            contact_x,
            contact_y,
            SAFE_DISK_CENTER_Z,
        ),
        SIDE_SUCTION_ROTATION,
    )


def get_postplace_retreat_pose(
    disk_name,
    peg_name,
    level,
):
    """
    After DETACH the suction tool retreats horizontally
    away from the placed disk.

    This is safe because the disk is no longer attached.
    """

    T_base_disk = get_disk_transform(
        disk_name=disk_name,
        peg_name=peg_name,
        level=level,
    )

    radius = DISK_OUTER_RADIUS[
        disk_name
    ]

    T_disk_tool = compose(
        translation_matrix(
            -(
                radius
                + POSTPLACE_RETREAT_DISTANCE
            ),
            0.0,
            0.0,
        ),
        SIDE_SUCTION_ROTATION,
    )

    return compose(
        T_base_disk,
        T_disk_tool,
    )


# =========================================================
# Planner
# =========================================================

class SideSuctionMove1PlanTest:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "side_suction_move1_plan_test"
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
                "side_suction_move1_plan_test_moveit_py"
            ),
            config_dict=moveit_config,
        )

        self.arm = (
            self.robot.get_planning_component(
                PLANNING_GROUP
            )
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        self.logger.info(
            "Side-suction Move 1 planner initialized."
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
    # Initial virtual state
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
    # Terminal virtual state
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

            scene.current_state = (
                grasp_state
            )

            scene.current_state.update()

            success = (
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

        if not success:

            self.logger.error(
                "MoveIt rejected ATTACH."
            )

            return None

        if disk_name in world_object_ids:

            self.logger.error(
                f"{disk_name} remains in world "
                "after ATTACH."
            )

            return None

        if disk_name not in attached_object_ids:

            self.logger.error(
                f"{disk_name} is not attached."
            )

            return None

        if attached_state_collision:

            self.logger.error(
                "Attached state is in collision."
            )

            return None

        self.logger.info(
            f"{disk_name} removed from world."
        )

        self.logger.info(
            f"{disk_name} attached to {TIP_LINK}."
        )

        self.logger.info(
            "Virtual ATTACH validated."
        )

        return attached_state

    # =====================================================
    # Virtual DETACH
    # =====================================================

    def virtual_detach(
        self,
        disk_name,
        place_state,
    ):

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"VIRTUAL DETACH: {disk_name}"
        )

        self.logger.info(
            "======================================"
        )

        detach_object = (
            AttachedCollisionObject()
        )

        detach_object.link_name = (
            TIP_LINK
        )

        detach_object.object.id = (
            disk_name
        )

        detach_object.object.operation = (
            CollisionObject.REMOVE
        )

        with (
            self.planning_scene_monitor.read_write()
            as scene
        ):

            scene.current_state = (
                place_state
            )

            scene.current_state.update()

            success = (
                scene.process_attached_collision_object(
                    detach_object
                )
            )

            scene.current_state.update()

            scene_msg = (
                scene.planning_scene_message
            )

            attached_object_ids = {
                attached.object.id
                for attached
                in (
                    scene_msg
                    .robot_state
                    .attached_collision_objects
                )
            }

            world_object_ids = {
                collision_object.id
                for collision_object
                in scene_msg.world.collision_objects
            }

            # -------------------------------------------------
            # If the binding removes the attached object without
            # restoring it to the world, explicitly restore the
            # disk at its known destination Hanoi pose.
            # -------------------------------------------------

            if (
                disk_name
                not in world_object_ids
            ):

                placed_disk = (
                    create_disk_object(
                        disk_name=disk_name,
                        peg_name=DESTINATION_PEG,
                        level=DESTINATION_LEVEL,
                    )
                )

                scene.apply_collision_object(
                    placed_disk
                )

                scene.current_state.update()

            detached_state = copy.deepcopy(
                scene.current_state
            )

            scene_msg = (
                scene.planning_scene_message
            )

            final_world_object_ids = {
                collision_object.id
                for collision_object
                in scene_msg.world.collision_objects
            }

            final_attached_object_ids = {
                attached.object.id
                for attached
                in (
                    scene_msg
                    .robot_state
                    .attached_collision_objects
                )
            }

            detached_collision = (
                scene.is_state_colliding(
                    robot_state=detached_state,
                    joint_model_group_name=(
                        PLANNING_GROUP
                    ),
                    verbose=False,
                )
            )

        if not success:

            self.logger.error(
                "MoveIt rejected DETACH."
            )

            return None

        if (
            disk_name
            in final_attached_object_ids
        ):

            self.logger.error(
                f"{disk_name} remains attached "
                "after DETACH."
            )

            return None

        if (
            disk_name
            not in final_world_object_ids
        ):

            self.logger.error(
                f"{disk_name} is missing from "
                "the collision world after DETACH."
            )

            return None

        if detached_collision:

            self.logger.error(
                "Detached place state is in collision."
            )

            return None

        self.logger.info(
            f"{disk_name} detached from {TIP_LINK}."
        )

        self.logger.info(
            f"{disk_name} restored to collision world "
            f"at {DESTINATION_PEG} "
            f"L{DESTINATION_LEVEL}."
        )

        self.logger.info(
            "Virtual DETACH validated."
        )

        return detached_state

    # =====================================================
    # Run Move 1
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "SIDE-SUCTION MOVE 1 PLAN TEST"
        )

        self.logger.info(
            "NO TRAJECTORY WILL BE EXECUTED"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"Move:"
        )

        self.logger.info(
            f"  {DISK_NAME}: "
            f"{SOURCE_PEG} L{SOURCE_LEVEL} "
            f"-> "
            f"{DESTINATION_PEG} "
            f"L{DESTINATION_LEVEL}"
        )

        self.logger.info(
            f"Table top z = "
            f"{TABLE_TOP_Z:.3f} m"
        )

        self.logger.info(
            f"Peg top z = "
            f"{PEG_TOP_Z:.3f} m"
        )

        self.logger.info(
            f"Safe disk-centre z = "
            f"{SAFE_DISK_CENTER_Z:.3f} m"
        )

        if not self.load_hanoi_environment():

            self.logger.error(
                "Environment loading failed."
            )

            return False

        state_0 = (
            self.get_initial_virtual_state()
        )

        # =================================================
        # Generate task poses
        # =================================================

        T_pregrasp = (
            get_side_suction_pregrasp_pose(
                DISK_NAME,
                SOURCE_PEG,
                SOURCE_LEVEL,
            )
        )

        T_grasp = (
            get_side_suction_grasp_pose(
                DISK_NAME,
                SOURCE_PEG,
                SOURCE_LEVEL,
            )
        )

        T_lift = (
            get_safe_lift_pose(
                DISK_NAME,
                SOURCE_PEG,
            )
        )

        T_transfer = (
            get_safe_lift_pose(
                DISK_NAME,
                DESTINATION_PEG,
            )
        )

        T_place = (
            get_side_suction_grasp_pose(
                DISK_NAME,
                DESTINATION_PEG,
                DESTINATION_LEVEL,
            )
        )

        T_retreat = (
            get_postplace_retreat_pose(
                DISK_NAME,
                DESTINATION_PEG,
                DESTINATION_LEVEL,
            )
        )

        # =================================================
        # PREGRASP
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
                "Move 1 failed at PREGRASP."
            )

            return False

        # =================================================
        # GRASP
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
                "Move 1 failed at GRASP."
            )

            return False

        # =================================================
        # ATTACH
        # =================================================

        state_2_attached = (
            self.virtual_attach(
                DISK_NAME,
                state_2,
            )
        )

        if state_2_attached is None:

            self.logger.error(
                "Move 1 failed at ATTACH."
            )

            return False

        # =================================================
        # VERTICAL-LIFT TARGET
        # =================================================
        #
        # Same x/y as the grasp contact.
        # Only z is increased.
        # =================================================

        (
            lift_trajectory,
            state_3,
        ) = self.plan_segment(
            start_state=state_2_attached,
            target_transform=T_lift,
            label="LIFT",
        )

        if lift_trajectory is None:

            self.logger.error(
                "Move 1 failed at LIFT."
            )

            return False

        # =================================================
        # TRANSFER
        # =================================================

        (
            transfer_trajectory,
            state_4,
        ) = self.plan_segment(
            start_state=state_3,
            target_transform=T_transfer,
            label="TRANSFER",
        )

        if transfer_trajectory is None:

            self.logger.error(
                "Move 1 failed at TRANSFER."
            )

            return False

        # =================================================
        # LOWER / PLACE
        # =================================================

        (
            place_trajectory,
            state_5,
        ) = self.plan_segment(
            start_state=state_4,
            target_transform=T_place,
            label="LOWER_TO_PLACE",
        )

        if place_trajectory is None:

            self.logger.error(
                "Move 1 failed at LOWER_TO_PLACE."
            )

            return False

        # =================================================
        # DETACH
        # =================================================

        state_5_detached = (
            self.virtual_detach(
                DISK_NAME,
                state_5,
            )
        )

        if state_5_detached is None:

            self.logger.error(
                "Move 1 failed at DETACH."
            )

            return False

        # =================================================
        # RETREAT
        # =================================================

        (
            retreat_trajectory,
            state_6,
        ) = self.plan_segment(
            start_state=state_5_detached,
            target_transform=T_retreat,
            label="RETREAT",
        )

        if retreat_trajectory is None:

            self.logger.error(
                "Move 1 failed at RETREAT."
            )

            return False

        # =================================================
        # Success
        # =================================================

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "SIDE-SUCTION MOVE 1 PLAN PASSED"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Validated virtual sequence:"
        )

        self.logger.info(
            "PREGRASP"
        )

        self.logger.info(
            "-> GRASP"
        )

        self.logger.info(
            "-> ATTACH"
        )

        self.logger.info(
            "-> LIFT"
        )

        self.logger.info(
            "-> TRANSFER"
        )

        self.logger.info(
            "-> LOWER_TO_PLACE"
        )

        self.logger.info(
            "-> DETACH"
        )

        self.logger.info(
            "-> RETREAT"
        )

        self.logger.info("")
        self.logger.info(
            "No trajectory was executed."
        )

        self.logger.info(
            "All motion segments were planned "
            "from their virtual predecessor state."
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
        SideSuctionMove1PlanTest()
    )

    planner.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
