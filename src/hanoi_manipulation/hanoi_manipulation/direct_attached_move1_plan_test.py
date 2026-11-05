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
)

from hanoi_manipulation.task_geometry import (
    TABLE_TOP_Z,
    PEG_X,
    PEG_Y,
    DISK_HEIGHT,
    DISK_OUTER_RADIUS,
    translation_matrix,
    rotation_y,
    rotation_z,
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
MAX_PLANNING_CANDIDATES = 20


# =========================================================
# Experimental puzzle geometry
# =========================================================
#
# Current permanent geometry:
#
#     TABLE_TOP_Z = 0.025 m
#
# Height scan found a strong Move-1 candidate at:
#
#     table top = 0.075 m
#
# Therefore this diagnostic raises the COMPLETE Hanoi
# environment by:
#
#     +0.050 m
#
# without modifying task_geometry.py or scene_geometry.py.
# =========================================================

TEST_TABLE_TOP_Z = 0.075

SCENE_Z_OFFSET = (
    TEST_TABLE_TOP_Z
    - TABLE_TOP_Z
)


# =========================================================
# Move 1
# =========================================================

DISK_NAME = "disk_3"

SOURCE_PEG = "peg_1"
SOURCE_LEVEL = 2

DESTINATION_PEG = "peg_3"
DESTINATION_LEVEL = 0


# =========================================================
# Side-suction orientation
# =========================================================
#
# Physical suction axis:
#
#     tool local +Z
#
# Base side-suction alignment:
#
#     Ry(+90 deg)
#
# Selected suction-axis roll from the height scan:
#
#     -60 deg
#
# Final:
#
#     R = Ry(+90 deg) * Rz(-60 deg)
# =========================================================

SUCTION_ROLL_DEG = -60.0


def get_side_suction_rotation():

    phi = math.radians(
        SUCTION_ROLL_DEG
    )

    return compose(
        rotation_y(
            math.pi / 2.0
        ),
        rotation_z(
            phi
        ),
    )


# =========================================================
# Contact-pose geometry
# =========================================================

def get_contact_pose(
    peg_name,
    level,
):
    """
    Generate the side-suction contact pose for disk_3.

    tool0 is placed on the negative-X outer surface
    of the disk.

    The disk centre height uses the experimental
    TABLE_TOP_Z = 0.075 m.
    """

    radius = DISK_OUTER_RADIUS[
        DISK_NAME
    ]

    x = (
        PEG_X
        - radius
    )

    y = PEG_Y[
        peg_name
    ]

    z = (
        TEST_TABLE_TOP_Z
        + DISK_HEIGHT / 2.0
        + level * DISK_HEIGHT
    )

    return compose(
        translation_matrix(
            x,
            y,
            z,
        ),
        get_side_suction_rotation(),
    )


# =========================================================
# Direct-attached planner
# =========================================================

class DirectAttachedMove1PlanTest:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "direct_attached_move1_plan_test"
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
                "direct_attached_move1_plan_test_moveit_py"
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
            "Direct attached Move-1 planner initialized."
        )

    # =====================================================
    # Experimental raised scene
    # =====================================================

    def load_raised_hanoi_environment(self):

        self.logger.info(
            "Loading raised Hanoi environment..."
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

                for primitive_pose in (
                    collision_object.primitive_poses
                ):

                    primitive_pose.position.z += (
                        SCENE_Z_OFFSET
                    )

                for mesh_pose in (
                    collision_object.mesh_poses
                ):

                    mesh_pose.position.z += (
                        SCENE_Z_OFFSET
                    )

                scene.apply_collision_object(
                    collision_object
                )

                self.logger.info(
                    f"Applied raised collision object: "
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
                "Raised Planning Scene is incomplete."
            )

            for object_id in sorted(
                missing_ids
            ):

                self.logger.error(
                    f"Missing: {object_id}"
                )

            return False

        self.logger.info(
            f"Scene raised by "
            f"{SCENE_Z_OFFSET:.3f} m."
        )

        self.logger.info(
            f"Experimental table top = "
            f"{TEST_TABLE_TOP_Z:.3f} m."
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
            f"{label}: validating "
            f"{waypoint_count} trajectory waypoints."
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

                    self.logger.error(
                        f"{label}: collision at "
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

                    return False

        self.logger.info(
            f"{label}: "
            "trajectory validation PASSED."
        )

        return True

    # =====================================================
    # Terminal state
    # =====================================================

    def get_terminal_state(
        self,
        trajectory,
    ):

        if len(
            trajectory
        ) == 0:

            raise RuntimeError(
                "Cannot extract terminal state "
                "from empty trajectory."
            )

        terminal_state = copy.deepcopy(
            trajectory[
                len(
                    trajectory
                )
                - 1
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
            f"Target x = "
            f"{target_pose.position.x:.4f}"
        )

        self.logger.info(
            f"Target y = "
            f"{target_pose.position.y:.4f}"
        )

        self.logger.info(
            f"Target z = "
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
                f"{label}: "
                f"collision-free IK candidate "
                f"{planning_candidates} "
                f"found on attempt {attempt}."
            )

            self.arm.set_start_state(
                robot_state=start_state
            )

            self.arm.set_goal_state(
                robot_state=goal_state
            )

            self.logger.info(
                f"{label}: "
                f"trying OMPL candidate "
                f"{planning_candidates}..."
            )

            plan_result = (
                self.arm.plan()
            )

            if not plan_result:

                self.logger.warning(
                    f"{label}: "
                    f"OMPL failed for candidate "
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

            valid = (
                self.validate_trajectory(
                    trajectory,
                    label,
                )
            )

            if not valid:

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
    # Virtual attach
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

            attached_collision = (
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
                "MoveIt rejected virtual ATTACH."
            )

            return None

        if (
            disk_name
            in world_object_ids
        ):

            self.logger.error(
                f"{disk_name} remains in world "
                "after ATTACH."
            )

            return None

        if (
            disk_name
            not in attached_object_ids
        ):

            self.logger.error(
                f"{disk_name} is not attached."
            )

            return None

        if attached_collision:

            self.logger.error(
                "Attached grasp state is "
                "in collision."
            )

            return None

        self.logger.info(
            "Virtual ATTACH validated."
        )

        return attached_state

    # =====================================================
    # Run
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "DIRECT ATTACHED MOVE 1 PLAN TEST"
        )

        self.logger.info(
            "NO TRAJECTORY WILL BE EXECUTED"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"Experimental table top: "
            f"{TEST_TABLE_TOP_Z:.3f} m"
        )

        self.logger.info(
            f"Suction roll: "
            f"{SUCTION_ROLL_DEG:+.0f} deg"
        )

        self.logger.info(
            "Required sequence:"
        )

        self.logger.info(
            "GRASP -> ATTACH -> DIRECT PLACE"
        )

        if not (
            self.load_raised_hanoi_environment()
        ):

            return False

        state_0 = (
            self.get_initial_virtual_state()
        )

        T_grasp = (
            get_contact_pose(
                SOURCE_PEG,
                SOURCE_LEVEL,
            )
        )

        T_place = (
            get_contact_pose(
                DESTINATION_PEG,
                DESTINATION_LEVEL,
            )
        )

        # =================================================
        # HOME -> GRASP
        # =================================================

        (
            grasp_trajectory,
            state_1,
        ) = self.plan_segment(
            start_state=state_0,
            target_transform=T_grasp,
            label="GRASP",
        )

        if grasp_trajectory is None:

            self.logger.error(
                "Direct Move 1 test failed "
                "at GRASP."
            )

            return False

        # =================================================
        # ATTACH
        # =================================================

        state_1_attached = (
            self.virtual_attach(
                DISK_NAME,
                state_1,
            )
        )

        if state_1_attached is None:

            self.logger.error(
                "Direct Move 1 test failed "
                "at ATTACH."
            )

            return False

        # =================================================
        # ATTACHED GRASP -> PLACE
        #
        # No LIFT waypoint.
        # No TRANSFER waypoint.
        # No LOWER waypoint.
        #
        # OMPL is free to find any collision-free
        # joint-space path between the two full poses.
        # =================================================

        (
            direct_trajectory,
            state_2,
        ) = self.plan_segment(
            start_state=state_1_attached,
            target_transform=T_place,
            label="DIRECT_ATTACHED_PLACE",
        )

        if direct_trajectory is None:

            self.logger.error(
                "DIRECT ATTACHED MOVE 1 FAILED."
            )

            self.logger.error(
                "No collision-free OMPL path "
                "was found from attached GRASP "
                "directly to PLACE."
            )

            return False

        # =================================================
        # Success
        # =================================================

        self.logger.info("")
        self.logger.info(
            "######################################"
        )

        self.logger.info(
            "DIRECT ATTACHED MOVE 1 PASSED"
        )

        self.logger.info(
            "######################################"
        )

        self.logger.info(
            "Validated virtual sequence:"
        )

        self.logger.info(
            "HOME -> GRASP"
        )

        self.logger.info(
            "GRASP -> ATTACH"
        )

        self.logger.info(
            "ATTACH -> DIRECT OMPL -> PLACE"
        )

        self.logger.info("")
        self.logger.info(
            "No explicit LIFT, TRANSFER, or "
            "LOWER waypoint was supplied."
        )

        self.logger.info(
            "The attached disk was included "
            "in PlanningScene collision checking."
        )

        self.logger.info(
            "No trajectory was executed."
        )

        self.logger.info(
            "######################################"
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
        DirectAttachedMove1PlanTest()
    )

    planner.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
