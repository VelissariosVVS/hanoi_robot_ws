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
    PEG_X,
    PEG_Y,
    DISK_HEIGHT,
    DISK_OUTER_RADIUS,
    TABLE_TOP_Z,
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

IK_ATTEMPTS = 25


# =========================================================
# Correct axial side-suction orientation
# =========================================================
#
# Physical suction axis:
#
#     tool local +Z
#
# Side suction:
#
#     tool +Z -> base +X
#
# =========================================================

SIDE_SUCTION_ROTATION = rotation_y(
    math.pi / 2.0
)


# =========================================================
# Failed low poses to diagnose
# =========================================================

FAILED_POSES = [
    {
        "name": "DISK3_PEG1_L0",
        "disk": "disk_3",
        "peg": "peg_1",
        "level": 0,
    },
    {
        "name": "DISK3_PEG3_L0",
        "disk": "disk_3",
        "peg": "peg_3",
        "level": 0,
    },
]


# =========================================================
# Scene variants
# =========================================================
#
# FULL:
#     table + all three pegs
#
# NO_TABLE:
#     all pegs, but no table
#
# NO_TARGET_PEG:
#     table + the other two pegs
#
# NO_PEGS:
#     table only
#
# This allows us to isolate whether the collision comes
# from the table, the target peg, another peg, or robot
# self-collision.
# =========================================================

SCENE_VARIANTS = [
    "FULL",
    "NO_TABLE",
    "NO_TARGET_PEG",
    "NO_PEGS",
]


# =========================================================
# Pose generation
# =========================================================

def disk_center_z(level):
    return (
        TABLE_TOP_Z
        + DISK_HEIGHT / 2.0
        + level * DISK_HEIGHT
    )


def get_contact_pose(
    disk_name,
    peg_name,
    level,
):
    """
    Side-suction contact pose.

    tool0 is placed on the negative-X outer surface
    of the disk.

    The suction axis points toward base +X.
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

    z = disk_center_z(
        level
    )

    return compose(
        translation_matrix(
            x,
            y,
            z,
        ),
        SIDE_SUCTION_ROTATION,
    )


# =========================================================
# Diagnostic
# =========================================================

class FailedPoseCollisionDebug:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "failed_pose_collision_debug"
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
                "failed_pose_collision_debug_moveit_py"
            ),
            config_dict=moveit_config,
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        self.logger.info(
            "Failed-pose collision debugger initialized."
        )

    # =====================================================
    # Load one scene variant
    # =====================================================

    def load_scene_variant(
        self,
        variant,
        target_peg,
    ):

        all_objects = (
            create_initial_environment()
        )

        selected_objects = []

        for collision_object in all_objects:

            object_id = (
                collision_object.id
            )

            # Disks are excluded from this diagnostic.
            if object_id.startswith(
                "disk_"
            ):
                continue

            if variant == "FULL":

                selected_objects.append(
                    collision_object
                )

            elif variant == "NO_TABLE":

                if object_id != "table":

                    selected_objects.append(
                        collision_object
                    )

            elif variant == "NO_TARGET_PEG":

                if object_id != target_peg:

                    selected_objects.append(
                        collision_object
                    )

            elif variant == "NO_PEGS":

                if object_id == "table":

                    selected_objects.append(
                        collision_object
                    )

            else:

                raise ValueError(
                    f"Unknown scene variant: "
                    f"{variant}"
                )

        with (
            self.planning_scene_monitor.read_write()
            as scene
        ):

            scene.remove_all_collision_objects()

            for collision_object in selected_objects:

                scene.apply_collision_object(
                    collision_object
                )

            scene.current_state.update()

        loaded_ids = [
            collision_object.id
            for collision_object
            in selected_objects
        ]

        self.logger.info(
            f"Scene {variant}: "
            + ", ".join(
                loaded_ids
            )
        )

    # =====================================================
    # Seed state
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
    # Evaluate pose
    # =====================================================

    def evaluate_pose(
        self,
        target_transform,
        verbose_first_collision=False,
    ):

        target_pose = transform_to_pose(
            target_transform
        )

        seed_state = (
            self.get_seed_state()
        )

        ik_count = 0
        free_count = 0
        collision_count = 0

        verbose_collision_printed = False

        for attempt in range(
            IK_ATTEMPTS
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

                if in_collision:

                    collision_count += 1

                    if (
                        verbose_first_collision
                        and
                        not verbose_collision_printed
                    ):

                        self.logger.info(
                            "Requesting verbose collision "
                            "report for first colliding "
                            "IK solution..."
                        )

                        scene.is_state_colliding(
                            robot_state=candidate_state,
                            joint_model_group_name=(
                                PLANNING_GROUP
                            ),
                            verbose=True,
                        )

                        verbose_collision_printed = True

                else:

                    free_count += 1

        return {
            "ik": ik_count,
            "free": free_count,
            "colliding": collision_count,
        }

    # =====================================================
    # Run
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "FAILED LOW-POSE COLLISION DEBUG"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "This test diagnoses the low "
            "disk_3 side-contact failures."
        )

        all_results = []

        for pose_spec in FAILED_POSES:

            pose_name = (
                pose_spec[
                    "name"
                ]
            )

            disk_name = (
                pose_spec[
                    "disk"
                ]
            )

            peg_name = (
                pose_spec[
                    "peg"
                ]
            )

            level = (
                pose_spec[
                    "level"
                ]
            )

            target_transform = (
                get_contact_pose(
                    disk_name,
                    peg_name,
                    level,
                )
            )

            x = target_transform[
                0,
                3,
            ]

            y = target_transform[
                1,
                3,
            ]

            z = target_transform[
                2,
                3,
            ]

            self.logger.info("")
            self.logger.info(
                "======================================"
            )

            self.logger.info(
                f"POSE: {pose_name}"
            )

            self.logger.info(
                "======================================"
            )

            self.logger.info(
                f"x={x:.3f}, "
                f"y={y:.3f}, "
                f"z={z:.3f}"
            )

            for variant in SCENE_VARIANTS:

                self.logger.info("")
                self.logger.info(
                    f"Testing scene variant: "
                    f"{variant}"
                )

                self.load_scene_variant(
                    variant=variant,
                    target_peg=peg_name,
                )

                result = (
                    self.evaluate_pose(
                        target_transform,
                        verbose_first_collision=(
                            variant == "FULL"
                        ),
                    )
                )

                result_record = {
                    "pose": pose_name,
                    "disk": disk_name,
                    "peg": peg_name,
                    "variant": variant,
                    "ik": result[
                        "ik"
                    ],
                    "free": result[
                        "free"
                    ],
                    "colliding": result[
                        "colliding"
                    ],
                }

                all_results.append(
                    result_record
                )

                self.logger.info(
                    f"{pose_name} | "
                    f"{variant} | "
                    f"IK={result['ik']} | "
                    f"free={result['free']} | "
                    f"colliding="
                    f"{result['colliding']}"
                )

        # =================================================
        # Summary
        # =================================================

        self.logger.info("")
        self.logger.info(
            "######################################"
        )

        self.logger.info(
            "COLLISION DEBUG SUMMARY"
        )

        self.logger.info(
            "######################################"
        )

        for result in all_results:

            self.logger.info(
                f"{result['pose']} | "
                f"{result['variant']} | "
                f"IK={result['ik']} | "
                f"free={result['free']} | "
                f"colliding="
                f"{result['colliding']}"
            )

        self.logger.info("")
        self.logger.info(
            "Interpretation:"
        )

        self.logger.info(
            "FULL free=0 but NO_TABLE free>0 "
            "=> table is responsible."
        )

        self.logger.info(
            "FULL free=0 but NO_TARGET_PEG free>0 "
            "=> target peg is responsible."
        )

        self.logger.info(
            "FULL free=0 but NO_PEGS free>0 "
            "=> one or more pegs are responsible."
        )

        self.logger.info(
            "If all variants remain free=0, "
            "robot self-collision or another "
            "geometric restriction is likely."
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Diagnostic completed."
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
        FailedPoseCollisionDebug()
    )

    diagnostic.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
