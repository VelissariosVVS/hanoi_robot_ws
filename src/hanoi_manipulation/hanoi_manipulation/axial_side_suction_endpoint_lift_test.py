import copy
import math
import os

import rclpy

from moveit.planning import MoveItPy

from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import (
    get_package_share_directory,
)

from hanoi_manipulation.scene_geometry import (
    create_initial_environment,
)

from hanoi_manipulation.task_geometry import (
    TABLE_TOP_Z,
    PEG_HEIGHT,
    PEG_X,
    PEG_Y,
    DISK_HEIGHT,
    DISK_OUTER_RADIUS,
    get_disk_transform,
    translation_matrix,
    rotation_y,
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

IK_ATTEMPTS_PER_POSE = 25


# =========================================================
# Safe transfer height
# =========================================================

TRANSFER_CLEARANCE = 0.020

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
# Correct side-suction orientation for axial tool
# =========================================================
#
# Physical tool axis:
#
#     local +Z
#
# For side suction from the robot-facing (-X) side
# of the disk, local +Z must point toward base +X.
#
# Ry(+90 deg) maps:
#
#     tool +Z -> base +X
#
# Therefore:
#
#     RPY = (0, +90, 0) deg
# =========================================================

SIDE_SUCTION_ROTATION = rotation_y(
    math.pi / 2.0
)


# =========================================================
# Hanoi solution
# =========================================================

HANOI_MOVES = [
    ("disk_3", "peg_1", "peg_3"),
    ("disk_2", "peg_1", "peg_2"),
    ("disk_3", "peg_3", "peg_2"),
    ("disk_1", "peg_1", "peg_3"),
    ("disk_3", "peg_2", "peg_1"),
    ("disk_2", "peg_2", "peg_3"),
    ("disk_3", "peg_1", "peg_3"),
]


# =========================================================
# Pose generation
# =========================================================

def get_contact_pose(
    disk_name,
    peg_name,
    level,
):
    """
    tool0 is the physical suction contact point.

    The tool approaches from the negative-X side.

    Contact translation relative to disk centre:

        x = -outer_radius
        y = 0
        z = 0

    Tool local +Z points toward disk centre.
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


def get_safe_height_pose(
    disk_name,
    peg_name,
):
    """
    Safe pose after vertical lift or before vertical lower.

    x and y remain equal to the side contact geometry.

    Only z changes to SAFE_DISK_CENTER_Z.
    """

    radius = DISK_OUTER_RADIUS[
        disk_name
    ]

    x = (
        PEG_X
        - radius
    )

    y = PEG_Y[
        peg_name
    ]

    return compose(
        translation_matrix(
            x,
            y,
            SAFE_DISK_CENTER_Z,
        ),
        SIDE_SUCTION_ROTATION,
    )


# =========================================================
# Diagnostic
# =========================================================

class AxialSideSuctionEndpointLiftTest:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "axial_side_suction_endpoint_lift_test"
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
                "axial_side_suction_endpoint_lift_test_moveit_py"
            ),
            config_dict=moveit_config,
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        self.logger.info(
            "Axial side-suction endpoint/lift test initialized."
        )

    # =====================================================
    # Static environment
    # =====================================================

    def load_static_environment(self):

        all_objects = (
            create_initial_environment()
        )

        static_objects = [
            collision_object
            for collision_object in all_objects
            if not collision_object.id.startswith(
                "disk_"
            )
        ]

        with (
            self.planning_scene_monitor.read_write()
            as scene
        ):

            scene.remove_all_collision_objects()

            for collision_object in static_objects:

                scene.apply_collision_object(
                    collision_object
                )

            scene.current_state.update()

        self.logger.info(
            "Static Hanoi environment loaded."
        )

    # =====================================================
    # Initial state
    # =====================================================

    def get_seed_state(self):

        with (
            self.planning_scene_monitor.read_only()
            as scene
        ):

            scene.current_state.update()

            seed_state = copy.deepcopy(
                scene.current_state
            )

        seed_state.update()

        return seed_state

    # =====================================================
    # Test one full pose
    # =====================================================

    def test_pose(
        self,
        seed_state,
        target_transform,
    ):

        target_pose = transform_to_pose(
            target_transform
        )

        ik_count = 0
        collision_free_count = 0

        for attempt in range(
            IK_ATTEMPTS_PER_POSE
        ):

            candidate_state = copy.deepcopy(
                seed_state
            )

            if attempt > 0:

                candidate_state.set_to_random_positions()

            candidate_state.update()

            ik_success = (
                candidate_state.set_from_ik(
                    PLANNING_GROUP,
                    target_pose,
                    TIP_LINK,
                )
            )

            if not ik_success:

                continue

            ik_count += 1

            candidate_state.update()

            with (
                self.planning_scene_monitor.read_only()
                as scene
            ):

                in_collision = (
                    scene.is_state_colliding(
                        robot_state=candidate_state,
                        joint_model_group_name=(
                            PLANNING_GROUP
                        ),
                        verbose=False,
                    )
                )

            if not in_collision:

                collision_free_count += 1

        return (
            ik_count,
            collision_free_count,
        )

    # =====================================================
    # Run
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "AXIAL SIDE-SUCTION ENDPOINT + LIFT TEST"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Physical suction axis: tool local +Z"
        )

        self.logger.info(
            "Side manipulation orientation:"
        )

        self.logger.info(
            "RPY = (0, 90, 0) deg"
        )

        self.logger.info(
            f"Table top z = "
            f"{TABLE_TOP_Z:.3f}"
        )

        self.logger.info(
            f"Peg top z = "
            f"{PEG_TOP_Z:.3f}"
        )

        self.logger.info(
            f"Safe disk-centre z = "
            f"{SAFE_DISK_CENTER_Z:.3f}"
        )

        self.load_static_environment()

        seed_state = (
            self.get_seed_state()
        )

        stacks = {
            "peg_1": [
                "disk_1",
                "disk_2",
                "disk_3",
            ],
            "peg_2": [],
            "peg_3": [],
        }

        results = []

        endpoint_number = 0

        for move_number, (
            disk_name,
            source_peg,
            destination_peg,
        ) in enumerate(
            HANOI_MOVES,
            start=1,
        ):

            if (
                not stacks[source_peg]
                or
                stacks[source_peg][-1]
                != disk_name
            ):

                raise RuntimeError(
                    f"Invalid logical Hanoi state "
                    f"at move {move_number}."
                )

            source_level = (
                len(
                    stacks[source_peg]
                )
                - 1
            )

            destination_level = (
                len(
                    stacks[destination_peg]
                )
            )

            # =============================================
            # Source contact
            # =============================================

            endpoint_number += 1

            source_contact = (
                get_contact_pose(
                    disk_name,
                    source_peg,
                    source_level,
                )
            )

            (
                ik_count,
                free_count,
            ) = self.test_pose(
                seed_state,
                source_contact,
            )

            results.append(
                {
                    "number": endpoint_number,
                    "move": move_number,
                    "phase": "GRASP",
                    "disk": disk_name,
                    "peg": source_peg,
                    "level": source_level,
                    "pose": source_contact,
                    "ik": ik_count,
                    "free": free_count,
                }
            )

            # =============================================
            # Source safe lift
            # =============================================

            endpoint_number += 1

            source_lift = (
                get_safe_height_pose(
                    disk_name,
                    source_peg,
                )
            )

            (
                ik_count,
                free_count,
            ) = self.test_pose(
                seed_state,
                source_lift,
            )

            results.append(
                {
                    "number": endpoint_number,
                    "move": move_number,
                    "phase": "LIFT",
                    "disk": disk_name,
                    "peg": source_peg,
                    "level": None,
                    "pose": source_lift,
                    "ik": ik_count,
                    "free": free_count,
                }
            )

            # =============================================
            # Destination safe transfer pose
            # =============================================

            endpoint_number += 1

            destination_high = (
                get_safe_height_pose(
                    disk_name,
                    destination_peg,
                )
            )

            (
                ik_count,
                free_count,
            ) = self.test_pose(
                seed_state,
                destination_high,
            )

            results.append(
                {
                    "number": endpoint_number,
                    "move": move_number,
                    "phase": "TRANSFER",
                    "disk": disk_name,
                    "peg": destination_peg,
                    "level": None,
                    "pose": destination_high,
                    "ik": ik_count,
                    "free": free_count,
                }
            )

            # =============================================
            # Destination contact
            # =============================================

            endpoint_number += 1

            destination_contact = (
                get_contact_pose(
                    disk_name,
                    destination_peg,
                    destination_level,
                )
            )

            (
                ik_count,
                free_count,
            ) = self.test_pose(
                seed_state,
                destination_contact,
            )

            results.append(
                {
                    "number": endpoint_number,
                    "move": move_number,
                    "phase": "PLACE",
                    "disk": disk_name,
                    "peg": destination_peg,
                    "level": destination_level,
                    "pose": destination_contact,
                    "ik": ik_count,
                    "free": free_count,
                }
            )

            stacks[source_peg].pop()

            stacks[destination_peg].append(
                disk_name
            )

        # =================================================
        # Summary
        # =================================================

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "AXIAL SIDE-SUCTION TEST SUMMARY"
        )

        self.logger.info(
            "======================================"
        )

        valid_count = 0

        for result in results:

            T = result[
                "pose"
            ]

            x = T[0, 3]
            y = T[1, 3]
            z = T[2, 3]

            valid = (
                result["free"] > 0
            )

            if valid:

                valid_count += 1
                status = "VALID"

            else:

                status = "INVALID"

            if result["level"] is None:

                level_text = "-"

            else:

                level_text = (
                    f"L{result['level']}"
                )

            self.logger.info(
                f"Endpoint "
                f"{result['number']:02d}/28 | "
                f"Move {result['move']} | "
                f"{result['phase']} | "
                f"{result['disk']} | "
                f"{result['peg']} "
                f"{level_text} | "
                f"x={x:.3f}, "
                f"y={y:.3f}, "
                f"z={z:.3f} | "
                f"{status} "
                f"(IK={result['ik']}, "
                f"free={result['free']})"
            )

        self.logger.info("")
        self.logger.info(
            "--------------------------------------"
        )

        self.logger.info(
            f"VALID ENDPOINTS: "
            f"{valid_count}/28"
        )

        self.logger.info(
            "--------------------------------------"
        )

        invalid_results = [
            result
            for result in results
            if result["free"] == 0
        ]

        if not invalid_results:

            self.logger.info(
                "ALL CONTACT, LIFT AND TRANSFER "
                "ENDPOINTS ARE FEASIBLE."
            )

        else:

            self.logger.warning(
                f"{len(invalid_results)} "
                "endpoint(s) remain invalid."
            )

            for result in invalid_results:

                self.logger.warning(
                    f"FAILED: "
                    f"Move {result['move']} "
                    f"{result['phase']} "
                    f"{result['disk']} "
                    f"{result['peg']} "
                    f"(IK={result['ik']}, "
                    f"free={result['free']})"
                )

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Test completed."
        )

        self.logger.info(
            "======================================"
        )


# =========================================================
# Main
# =========================================================

def main(args=None):

    rclpy.init(
        args=args
    )

    diagnostic = (
        AxialSideSuctionEndpointLiftTest()
    )

    diagnostic.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
