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
    create_table_object,
    create_peg_object,
)

from hanoi_manipulation.task_geometry import (
    TABLE_TOP_Z,
    PEG_HEIGHT,
    PEG_Y,
    DISK_HEIGHT,
    DISK_OUTER_RADIUS,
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


# =========================================================
# Search configuration
# =========================================================

PEG_X_CANDIDATES = [
    0.210,
    0.220,
    0.230,
    0.240,
    0.250,
]

CLEARANCE_CANDIDATES = [
    0.005,
    0.010,
    0.015,
    0.020,
]

FAST_IK_ATTEMPTS = 8

FINAL_IK_ATTEMPTS = 25

TOP_LAYOUTS_TO_VALIDATE = 3


# =========================================================
# Correct side-suction orientation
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
# Therefore:
#
#     R = Ry(+90 deg)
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
# Candidate geometry helpers
# =========================================================

def disk_center_z(
    level,
):
    return (
        TABLE_TOP_Z
        + DISK_HEIGHT / 2.0
        + level * DISK_HEIGHT
    )


def get_contact_pose(
    peg_x,
    disk_name,
    peg_name,
    level,
):
    """
    Side-suction contact point.

    The tool approaches from the negative-X side
    of the disk.

    tool0 lies exactly on the outer surface of
    the disk.
    """

    radius = DISK_OUTER_RADIUS[
        disk_name
    ]

    contact_x = (
        peg_x
        - radius
    )

    contact_y = PEG_Y[
        peg_name
    ]

    contact_z = disk_center_z(
        level
    )

    return compose(
        translation_matrix(
            contact_x,
            contact_y,
            contact_z,
        ),
        SIDE_SUCTION_ROTATION,
    )


def get_safe_height_pose(
    peg_x,
    clearance,
    disk_name,
    peg_name,
):
    """
    Safe lift / transfer endpoint.

    The complete disk must clear the top of the peg.

    disk-centre z:

        peg top
        + disk half-height
        + requested clearance
    """

    radius = DISK_OUTER_RADIUS[
        disk_name
    ]

    contact_x = (
        peg_x
        - radius
    )

    contact_y = PEG_Y[
        peg_name
    ]

    peg_top_z = (
        TABLE_TOP_Z
        + PEG_HEIGHT
    )

    safe_disk_center_z = (
        peg_top_z
        + DISK_HEIGHT / 2.0
        + clearance
    )

    return compose(
        translation_matrix(
            contact_x,
            contact_y,
            safe_disk_center_z,
        ),
        SIDE_SUCTION_ROTATION,
    )


# =========================================================
# Diagnostic
# =========================================================

class PuzzleLayoutScan:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "puzzle_layout_scan"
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
                "puzzle_layout_scan_moveit_py"
            ),
            config_dict=moveit_config,
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        self.logger.info(
            "Puzzle-layout scan initialized."
        )

    # =====================================================
    # Candidate Planning Scene
    # =====================================================

    def load_candidate_environment(
        self,
        peg_x,
    ):
        """
        Load:

            table
            peg_1
            peg_2
            peg_3

        at the candidate PEG_X.

        Disks are deliberately excluded so this scan
        isolates robot reachability and collisions
        against the table and pegs.
        """

        table = create_table_object()

        pegs = []

        for peg_name in [
            "peg_1",
            "peg_2",
            "peg_3",
        ]:

            peg = create_peg_object(
                peg_name
            )

            peg.primitive_poses[
                0
            ].position.x = peg_x

            pegs.append(
                peg
            )

        with (
            self.planning_scene_monitor.read_write()
            as scene
        ):

            scene.remove_all_collision_objects()

            scene.apply_collision_object(
                table
            )

            for peg in pegs:

                scene.apply_collision_object(
                    peg
                )

            scene.current_state.update()

    # =====================================================
    # Seed RobotState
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
    # Test one endpoint
    # =====================================================

    def test_pose(
        self,
        seed_state,
        target_transform,
        attempts,
    ):

        target_pose = transform_to_pose(
            target_transform
        )

        ik_count = 0
        free_count = 0

        for attempt in range(
            attempts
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

                free_count += 1

        return (
            ik_count,
            free_count,
        )

    # =====================================================
    # Generate all 28 endpoint specifications
    # =====================================================

    def generate_endpoint_specs(
        self,
        peg_x,
        clearance,
    ):

        stacks = {
            "peg_1": [
                "disk_1",
                "disk_2",
                "disk_3",
            ],
            "peg_2": [],
            "peg_3": [],
        }

        endpoints = []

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

            destination_level = len(
                stacks[
                    destination_peg
                ]
            )

            endpoints.append(
                {
                    "move": move_number,
                    "phase": "GRASP",
                    "disk": disk_name,
                    "peg": source_peg,
                    "level": source_level,
                    "pose": get_contact_pose(
                        peg_x,
                        disk_name,
                        source_peg,
                        source_level,
                    ),
                }
            )

            endpoints.append(
                {
                    "move": move_number,
                    "phase": "LIFT",
                    "disk": disk_name,
                    "peg": source_peg,
                    "level": None,
                    "pose": get_safe_height_pose(
                        peg_x,
                        clearance,
                        disk_name,
                        source_peg,
                    ),
                }
            )

            endpoints.append(
                {
                    "move": move_number,
                    "phase": "TRANSFER",
                    "disk": disk_name,
                    "peg": destination_peg,
                    "level": None,
                    "pose": get_safe_height_pose(
                        peg_x,
                        clearance,
                        disk_name,
                        destination_peg,
                    ),
                }
            )

            endpoints.append(
                {
                    "move": move_number,
                    "phase": "PLACE",
                    "disk": disk_name,
                    "peg": destination_peg,
                    "level": destination_level,
                    "pose": get_contact_pose(
                        peg_x,
                        disk_name,
                        destination_peg,
                        destination_level,
                    ),
                }
            )

            stacks[
                source_peg
            ].pop()

            stacks[
                destination_peg
            ].append(
                disk_name
            )

        return endpoints

    # =====================================================
    # Evaluate one layout
    # =====================================================

    def evaluate_layout(
        self,
        peg_x,
        clearance,
        attempts,
        detailed=False,
    ):

        self.load_candidate_environment(
            peg_x
        )

        seed_state = (
            self.get_seed_state()
        )

        endpoints = (
            self.generate_endpoint_specs(
                peg_x,
                clearance,
            )
        )

        valid_count = 0
        total_ik = 0
        total_free = 0
        minimum_free = None

        endpoint_results = []

        for endpoint in endpoints:

            (
                ik_count,
                free_count,
            ) = self.test_pose(
                seed_state,
                endpoint["pose"],
                attempts,
            )

            valid = (
                free_count > 0
            )

            if valid:

                valid_count += 1

            total_ik += ik_count
            total_free += free_count

            if minimum_free is None:

                minimum_free = (
                    free_count
                )

            else:

                minimum_free = min(
                    minimum_free,
                    free_count,
                )

            result = dict(
                endpoint
            )

            result[
                "ik"
            ] = ik_count

            result[
                "free"
            ] = free_count

            result[
                "valid"
            ] = valid

            endpoint_results.append(
                result
            )

        layout_result = {
            "peg_x": peg_x,
            "clearance": clearance,
            "valid_count": valid_count,
            "total_ik": total_ik,
            "total_free": total_free,
            "minimum_free": minimum_free,
            "endpoint_results": endpoint_results,
            "attempts": attempts,
        }

        if detailed:

            self.print_detailed_layout(
                layout_result
            )

        return layout_result

    # =====================================================
    # Ranking
    # =====================================================

    def ranking_key(
        self,
        result,
    ):
        """
        Prefer, in order:

        1. more valid endpoints
        2. larger minimum collision-free margin
        3. more total collision-free IK solutions
        4. more total IK solutions
        5. smaller clearance
        """

        return (
            result[
                "valid_count"
            ],
            result[
                "minimum_free"
            ],
            result[
                "total_free"
            ],
            result[
                "total_ik"
            ],
            -result[
                "clearance"
            ],
        )

    # =====================================================
    # Detailed printing
    # =====================================================

    def print_detailed_layout(
        self,
        result,
    ):

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "DETAILED LAYOUT VALIDATION"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"PEG_X = "
            f"{result['peg_x']:.3f} m"
        )

        self.logger.info(
            f"clearance = "
            f"{result['clearance'] * 1000.0:.0f} mm"
        )

        self.logger.info(
            f"IK attempts per pose = "
            f"{result['attempts']}"
        )

        for index, endpoint in enumerate(
            result[
                "endpoint_results"
            ],
            start=1,
        ):

            T = endpoint[
                "pose"
            ]

            x = T[
                0,
                3,
            ]

            y = T[
                1,
                3,
            ]

            z = T[
                2,
                3,
            ]

            if endpoint[
                "valid"
            ]:

                status = "VALID"

            else:

                status = "INVALID"

            if endpoint[
                "level"
            ] is None:

                level_text = "-"

            else:

                level_text = (
                    f"L"
                    f"{endpoint['level']}"
                )

            self.logger.info(
                f"Endpoint "
                f"{index:02d}/28 | "
                f"Move "
                f"{endpoint['move']} | "
                f"{endpoint['phase']} | "
                f"{endpoint['disk']} | "
                f"{endpoint['peg']} "
                f"{level_text} | "
                f"x={x:.3f}, "
                f"y={y:.3f}, "
                f"z={z:.3f} | "
                f"{status} "
                f"(IK={endpoint['ik']}, "
                f"free={endpoint['free']})"
            )

        self.logger.info(
            f"VALID ENDPOINTS: "
            f"{result['valid_count']}/28"
        )

        self.logger.info(
            f"Minimum free count: "
            f"{result['minimum_free']}"
        )

        self.logger.info(
            f"Total collision-free IK: "
            f"{result['total_free']}"
        )

    # =====================================================
    # Run
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "HANOI PUZZLE LAYOUT SCAN"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Searching puzzle X-position and "
            "transfer clearance."
        )

        self.logger.info(
            "Stage 1:"
        )

        self.logger.info(
            f"  {FAST_IK_ATTEMPTS} IK attempts "
            "per endpoint"
        )

        total_layouts = (
            len(
                PEG_X_CANDIDATES
            )
            * len(
                CLEARANCE_CANDIDATES
            )
        )

        stage1_results = []

        layout_index = 0

        for peg_x in (
            PEG_X_CANDIDATES
        ):

            for clearance in (
                CLEARANCE_CANDIDATES
            ):

                layout_index += 1

                self.logger.info("")
                self.logger.info(
                    f"Testing layout "
                    f"{layout_index}/"
                    f"{total_layouts}: "
                    f"PEG_X={peg_x:.3f}, "
                    f"clearance="
                    f"{clearance * 1000.0:.0f} mm"
                )

                result = (
                    self.evaluate_layout(
                        peg_x=peg_x,
                        clearance=clearance,
                        attempts=FAST_IK_ATTEMPTS,
                    )
                )

                stage1_results.append(
                    result
                )

                self.logger.info(
                    f"Result: "
                    f"{result['valid_count']}/28, "
                    f"free="
                    f"{result['total_free']}, "
                    f"IK="
                    f"{result['total_ik']}"
                )

        ranked_stage1 = sorted(
            stage1_results,
            key=self.ranking_key,
            reverse=True,
        )

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "STAGE 1 RANKING"
        )

        self.logger.info(
            "======================================"
        )

        for rank, result in enumerate(
            ranked_stage1,
            start=1,
        ):

            self.logger.info(
                f"Rank #{rank:02d}: "
                f"PEG_X="
                f"{result['peg_x']:.3f}, "
                f"clearance="
                f"{result['clearance'] * 1000.0:.0f} mm "
                f"-> "
                f"{result['valid_count']}/28, "
                f"min_free="
                f"{result['minimum_free']}, "
                f"total_free="
                f"{result['total_free']}, "
                f"total_IK="
                f"{result['total_ik']}"
            )

        # =================================================
        # Stage 2
        # =================================================

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "STAGE 2: TOP LAYOUT VALIDATION"
        )

        self.logger.info(
            "======================================"
        )

        stage2_results = []

        for rank, candidate in enumerate(
            ranked_stage1[
                :TOP_LAYOUTS_TO_VALIDATE
            ],
            start=1,
        ):

            self.logger.info("")
            self.logger.info(
                f"Re-validating candidate "
                f"#{rank}: "
                f"PEG_X="
                f"{candidate['peg_x']:.3f}, "
                f"clearance="
                f"{candidate['clearance'] * 1000.0:.0f} mm"
            )

            validated = (
                self.evaluate_layout(
                    peg_x=candidate[
                        "peg_x"
                    ],
                    clearance=candidate[
                        "clearance"
                    ],
                    attempts=FINAL_IK_ATTEMPTS,
                )
            )

            stage2_results.append(
                validated
            )

        ranked_stage2 = sorted(
            stage2_results,
            key=self.ranking_key,
            reverse=True,
        )

        # =================================================
        # Final summary
        # =================================================

        self.logger.info("")
        self.logger.info(
            "######################################"
        )

        self.logger.info(
            "FINAL PUZZLE LAYOUT SUMMARY"
        )

        self.logger.info(
            "######################################"
        )

        for rank, result in enumerate(
            ranked_stage2,
            start=1,
        ):

            self.logger.info(
                f"FINAL Rank #{rank}: "
                f"PEG_X="
                f"{result['peg_x']:.3f} m, "
                f"clearance="
                f"{result['clearance'] * 1000.0:.0f} mm "
                f"-> "
                f"{result['valid_count']}/28, "
                f"min_free="
                f"{result['minimum_free']}, "
                f"total_free="
                f"{result['total_free']}, "
                f"total_IK="
                f"{result['total_ik']}"
            )

        best_result = (
            ranked_stage2[
                0
            ]
        )

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "BEST VALIDATED LAYOUT"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"PEG_X = "
            f"{best_result['peg_x']:.3f} m"
        )

        self.logger.info(
            f"TRANSFER_CLEARANCE = "
            f"{best_result['clearance']:.3f} m"
        )

        self.logger.info(
            f"VALID ENDPOINTS = "
            f"{best_result['valid_count']}/28"
        )

        self.print_detailed_layout(
            best_result
        )

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        if (
            best_result[
                "valid_count"
            ]
            == 28
        ):

            self.logger.info(
                "A fully feasible candidate "
                "layout was found."
            )

        else:

            self.logger.warning(
                "No 28/28 candidate was found "
                "inside the current search grid."
            )

        self.logger.info(
            "Puzzle-layout scan completed."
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

    scan = PuzzleLayoutScan()

    scan.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
