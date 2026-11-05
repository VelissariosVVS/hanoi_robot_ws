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


PLANNING_GROUP = "arm"
TIP_LINK = "tool0"

IK_ATTEMPTS = 25


# =========================================================
# Heights to investigate
# =========================================================

TABLE_TOP_CANDIDATES = [
    0.025,
    0.050,
    0.075,
    0.100,
    0.125,
    0.150,
]


# =========================================================
# Wrist roll candidates
# =========================================================

ROLL_DEGREES = [
    -180,
    -165,
    -150,
    -135,
    -120,
    -105,
    -90,
    -75,
    -60,
    -45,
    -30,
    -15,
    0,
    15,
    30,
    45,
    60,
    75,
    90,
    105,
    120,
    135,
    150,
    165,
    180,
]


# =========================================================
# Move 1
# =========================================================

DISK_NAME = "disk_3"

SOURCE_PEG = "peg_1"
SOURCE_LEVEL = 2

DESTINATION_PEG = "peg_3"
DESTINATION_LEVEL = 0


# =========================================================
# Orientation
# =========================================================

def get_side_suction_rotation(
    roll_deg,
):

    phi = math.radians(
        roll_deg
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
# Pose generation
# =========================================================

def get_contact_pose(
    table_top_z,
    peg_name,
    level,
    roll_deg,
):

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
        table_top_z
        + DISK_HEIGHT / 2.0
        + level * DISK_HEIGHT
    )

    return compose(
        translation_matrix(
            x,
            y,
            z,
        ),
        get_side_suction_rotation(
            roll_deg
        ),
    )


# =========================================================
# Diagnostic
# =========================================================

class Move1HeightRollScan:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "move1_height_roll_scan"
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
                "move1_height_roll_scan_moveit_py"
            ),
            config_dict=moveit_config,
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

    # =====================================================
    # Candidate environment
    # =====================================================

    def load_environment(
        self,
        candidate_table_top,
    ):

        collision_objects = (
            create_initial_environment()
        )

        delta_z = (
            candidate_table_top
            - TABLE_TOP_Z
        )

        with (
            self.planning_scene_monitor.read_write()
            as scene
        ):

            scene.remove_all_collision_objects()

            for collision_object in collision_objects:

                if collision_object.id.startswith(
                    "disk_"
                ):
                    continue

                for primitive_pose in (
                    collision_object.primitive_poses
                ):

                    primitive_pose.position.z += (
                        delta_z
                    )

                for mesh_pose in (
                    collision_object.mesh_poses
                ):

                    mesh_pose.position.z += (
                        delta_z
                    )

                scene.apply_collision_object(
                    collision_object
                )

            scene.current_state.update()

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
    # Test one target pose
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
        free_count = 0

        for attempt in range(
            IK_ATTEMPTS
        ):

            state = copy.deepcopy(
                seed_state
            )

            if attempt > 0:

                state.set_to_random_positions()

            state.update()

            success = (
                state.set_from_ik(
                    PLANNING_GROUP,
                    target_pose,
                    TIP_LINK,
                )
            )

            if not success:

                continue

            ik_count += 1

            state.update()

            with (
                self.planning_scene_monitor.read_only()
                as scene
            ):

                colliding = (
                    scene.is_state_colliding(
                        robot_state=state,
                        joint_model_group_name=(
                            PLANNING_GROUP
                        ),
                        verbose=False,
                    )
                )

            if not colliding:

                free_count += 1

        return (
            ik_count,
            free_count,
        )

    # =====================================================
    # Run
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "MOVE 1 HEIGHT + ROLL SCAN"
        )

        self.logger.info(
            "======================================"
        )

        all_results = []

        for table_top in (
            TABLE_TOP_CANDIDATES
        ):

            self.logger.info("")
            self.logger.info(
                "======================================"
            )

            self.logger.info(
                f"TABLE TOP Z = "
                f"{table_top:.3f} m"
            )

            self.logger.info(
                "======================================"
            )

            self.load_environment(
                table_top
            )

            seed_state = (
                self.get_seed_state()
            )

            for roll_deg in (
                ROLL_DEGREES
            ):

                T_grasp = (
                    get_contact_pose(
                        table_top,
                        SOURCE_PEG,
                        SOURCE_LEVEL,
                        roll_deg,
                    )
                )

                T_place = (
                    get_contact_pose(
                        table_top,
                        DESTINATION_PEG,
                        DESTINATION_LEVEL,
                        roll_deg,
                    )
                )

                (
                    grasp_ik,
                    grasp_free,
                ) = self.test_pose(
                    seed_state,
                    T_grasp,
                )

                (
                    place_ik,
                    place_free,
                ) = self.test_pose(
                    seed_state,
                    T_place,
                )

                valid = (
                    grasp_free > 0
                    and
                    place_free > 0
                )

                result = {
                    "table_top": table_top,
                    "roll": roll_deg,
                    "grasp_ik": grasp_ik,
                    "grasp_free": grasp_free,
                    "place_ik": place_ik,
                    "place_free": place_free,
                    "valid": valid,
                }

                all_results.append(
                    result
                )

                status = (
                    "PASS"
                    if valid
                    else
                    "FAIL"
                )

                self.logger.info(
                    f"z={table_top:.3f} | "
                    f"roll={roll_deg:+4d} | "
                    f"{status} | "
                    f"GRASP "
                    f"IK={grasp_ik}, "
                    f"free={grasp_free} | "
                    f"PLACE "
                    f"IK={place_ik}, "
                    f"free={place_free}"
                )

        feasible = [
            result
            for result in all_results
            if result[
                "valid"
            ]
        ]

        feasible = sorted(
            feasible,
            key=lambda result: (
                min(
                    result[
                        "grasp_free"
                    ],
                    result[
                        "place_free"
                    ],
                ),
                result[
                    "grasp_free"
                ]
                + result[
                    "place_free"
                ],
            ),
            reverse=True,
        )

        self.logger.info("")
        self.logger.info(
            "######################################"
        )

        self.logger.info(
            "MOVE 1 HEIGHT + ROLL SUMMARY"
        )

        self.logger.info(
            "######################################"
        )

        if not feasible:

            self.logger.warning(
                "No tested height/roll combination "
                "made both GRASP and PLACE valid."
            )

        else:

            self.logger.info(
                f"FEASIBLE COMBINATIONS: "
                f"{len(feasible)}"
            )

            for rank, result in enumerate(
                feasible,
                start=1,
            ):

                self.logger.info(
                    f"Rank #{rank:02d} | "
                    f"table_top="
                    f"{result['table_top']:.3f} m | "
                    f"roll="
                    f"{result['roll']:+d} deg | "
                    f"GRASP free="
                    f"{result['grasp_free']} | "
                    f"PLACE free="
                    f"{result['place_free']}"
                )

            best = feasible[
                0
            ]

            self.logger.info("")
            self.logger.info(
                "BEST CANDIDATE:"
            )

            self.logger.info(
                f"TABLE_TOP_Z = "
                f"{best['table_top']:.3f} m"
            )

            self.logger.info(
                f"ROLL = "
                f"{best['roll']:+d} deg"
            )

            self.logger.info(
                f"GRASP free = "
                f"{best['grasp_free']}"
            )

            self.logger.info(
                f"PLACE free = "
                f"{best['place_free']}"
            )

        self.logger.info(
            "======================================"
        )


def main(args=None):

    rclpy.init(
        args=args
    )

    scan = (
        Move1HeightRollScan()
    )

    scan.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
