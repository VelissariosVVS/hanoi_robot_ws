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


# =========================================================
# Search configuration
# =========================================================

FAST_IK_ATTEMPTS = 10
FINAL_IK_ATTEMPTS = 25

TOP_ORIENTATIONS_TO_VALIDATE = 3


# =========================================================
# Safe transfer geometry
# =========================================================
#
# We use 10 mm clearance for this orientation search.
#
# Peg top:
#
#     0.025 + 0.200 = 0.225 m
#
# Disk half-height:
#
#     0.010 m
#
# Safe disk-centre height:
#
#     0.225 + 0.010 + 0.010
#     = 0.245 m
#
# =========================================================

TRANSFER_CLEARANCE = 0.010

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
# Roll candidates around suction axis
# =========================================================

ROLL_DEGREES = [
    -180,
    -150,
    -120,
    -90,
    -60,
    -30,
    0,
    30,
    60,
    90,
    120,
    150,
    180,
]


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
# Orientation construction
# =========================================================

def get_side_suction_rotation(
    roll_deg,
):
    """
    Construct a side-suction orientation.

    First:

        Ry(+90 deg)

    maps:

        tool local +Z
            ->
        base +X

    Then:

        Rz(phi)

    is applied in the local tool frame.

    Therefore:

        R = Ry(+90 deg) * Rz(phi)

    rotates the wrist around the suction axis without
    changing the direction of that suction axis.

    The suction axis remains directed toward base +X.
    """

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
# Pose helpers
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
    disk_name,
    peg_name,
    level,
    roll_deg,
):
    """
    Side-suction contact pose.

    tool0 is placed at the negative-X outer surface
    of the disk.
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

    orientation = (
        get_side_suction_rotation(
            roll_deg
        )
    )

    return compose(
        translation_matrix(
            x,
            y,
            z,
        ),
        orientation,
    )


def get_safe_height_pose(
    disk_name,
    peg_name,
    roll_deg,
):
    """
    Safe lift/transfer endpoint.

    x and y remain the same as the side-contact pose.
    Only z changes to the safe transfer height.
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

    orientation = (
        get_side_suction_rotation(
            roll_deg
        )
    )

    return compose(
        translation_matrix(
            x,
            y,
            SAFE_DISK_CENTER_Z,
        ),
        orientation,
    )


# =========================================================
# Diagnostic
# =========================================================

class SuctionAxisRollSearch:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "suction_axis_roll_search"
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
                "suction_axis_roll_search_moveit_py"
            ),
            config_dict=moveit_config,
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        self.logger.info(
            "Suction-axis roll search initialized."
        )

    # =====================================================
    # Static environment
    # =====================================================

    def load_static_environment(self):

        collision_objects = (
            create_initial_environment()
        )

        static_objects = [
            collision_object
            for collision_object
            in collision_objects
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
    # Test one pose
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
    # Generate all 28 endpoints
    # =====================================================

    def generate_endpoints(
        self,
        roll_deg,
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
                    f"Invalid Hanoi state "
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

            endpoints.append(
                {
                    "move": move_number,
                    "phase": "GRASP",
                    "disk": disk_name,
                    "peg": source_peg,
                    "level": source_level,
                    "pose": get_contact_pose(
                        disk_name,
                        source_peg,
                        source_level,
                        roll_deg,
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
                        disk_name,
                        source_peg,
                        roll_deg,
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
                        disk_name,
                        destination_peg,
                        roll_deg,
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
                        disk_name,
                        destination_peg,
                        destination_level,
                        roll_deg,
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
    # Evaluate one roll orientation
    # =====================================================

    def evaluate_roll(
        self,
        roll_deg,
        attempts,
    ):

        seed_state = (
            self.get_seed_state()
        )

        endpoints = (
            self.generate_endpoints(
                roll_deg
            )
        )

        valid_count = 0
        total_ik = 0
        total_free = 0

        endpoint_results = []

        for endpoint in endpoints:

            (
                ik_count,
                free_count,
            ) = self.test_pose(
                seed_state,
                endpoint[
                    "pose"
                ],
                attempts,
            )

            valid = (
                free_count > 0
            )

            if valid:

                valid_count += 1

            total_ik += ik_count
            total_free += free_count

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

        positive_free_counts = [
            result["free"]
            for result
            in endpoint_results
            if result["free"] > 0
        ]

        if positive_free_counts:

            minimum_positive_free = min(
                positive_free_counts
            )

        else:

            minimum_positive_free = 0

        return {
            "roll_deg": roll_deg,
            "valid_count": valid_count,
            "total_ik": total_ik,
            "total_free": total_free,
            "minimum_positive_free": (
                minimum_positive_free
            ),
            "endpoint_results": (
                endpoint_results
            ),
            "attempts": attempts,
        }

    # =====================================================
    # Ranking
    # =====================================================

    def ranking_key(
        self,
        result,
    ):

        return (
            result[
                "valid_count"
            ],
            result[
                "minimum_positive_free"
            ],
            result[
                "total_free"
            ],
            result[
                "total_ik"
            ],
        )

    # =====================================================
    # Detailed result
    # =====================================================

    def print_detailed_result(
        self,
        result,
    ):

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "DETAILED ORIENTATION RESULT"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"Suction-axis roll = "
            f"{result['roll_deg']} deg"
        )

        self.logger.info(
            f"IK attempts per endpoint = "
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
                    f"L{endpoint['level']}"
                )

            self.logger.info(
                f"Endpoint "
                f"{index:02d}/28 | "
                f"Move {endpoint['move']} | "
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
            "SUCTION-AXIS ROLL SEARCH"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Constraint:"
        )

        self.logger.info(
            "tool +Z remains aligned with base +X"
        )

        self.logger.info(
            "Only wrist roll around suction axis "
            "is varied."
        )

        self.logger.info(
            f"PEG_X = {PEG_X:.3f} m"
        )

        self.logger.info(
            f"Safe disk-centre z = "
            f"{SAFE_DISK_CENTER_Z:.3f} m"
        )

        self.load_static_environment()

        # =================================================
        # Stage 1
        # =================================================

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "STAGE 1: COARSE ROLL SEARCH"
        )

        self.logger.info(
            "======================================"
        )

        stage1_results = []

        for index, roll_deg in enumerate(
            ROLL_DEGREES,
            start=1,
        ):

            self.logger.info("")
            self.logger.info(
                f"Testing roll "
                f"{index}/{len(ROLL_DEGREES)}: "
                f"{roll_deg} deg"
            )

            result = (
                self.evaluate_roll(
                    roll_deg=roll_deg,
                    attempts=FAST_IK_ATTEMPTS,
                )
            )

            stage1_results.append(
                result
            )

            self.logger.info(
                f"roll={roll_deg:+4d} deg "
                f"-> "
                f"{result['valid_count']}/28, "
                f"free={result['total_free']}, "
                f"IK={result['total_ik']}"
            )

        ranked_stage1 = sorted(
            stage1_results,
            key=self.ranking_key,
            reverse=True,
        )

        self.logger.info("")
        self.logger.info(
            "######################################"
        )

        self.logger.info(
            "STAGE 1 ROLL RANKING"
        )

        self.logger.info(
            "######################################"
        )

        for rank, result in enumerate(
            ranked_stage1,
            start=1,
        ):

            self.logger.info(
                f"Rank #{rank:02d}: "
                f"roll="
                f"{result['roll_deg']:+4d} deg "
                f"-> "
                f"{result['valid_count']}/28, "
                f"min_positive_free="
                f"{result['minimum_positive_free']}, "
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
            "STAGE 2: TOP ROLL VALIDATION"
        )

        self.logger.info(
            "======================================"
        )

        stage2_results = []

        for rank, candidate in enumerate(
            ranked_stage1[
                :TOP_ORIENTATIONS_TO_VALIDATE
            ],
            start=1,
        ):

            roll_deg = candidate[
                "roll_deg"
            ]

            self.logger.info("")
            self.logger.info(
                f"Re-validating candidate "
                f"#{rank}: "
                f"roll={roll_deg:+d} deg"
            )

            validated = (
                self.evaluate_roll(
                    roll_deg=roll_deg,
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
            "FINAL SUCTION-AXIS ROLL SUMMARY"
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
                f"roll="
                f"{result['roll_deg']:+d} deg "
                f"-> "
                f"{result['valid_count']}/28, "
                f"min_positive_free="
                f"{result['minimum_positive_free']}, "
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
            "BEST VALIDATED SUCTION ROLL"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"ROLL = "
            f"{best_result['roll_deg']} deg"
        )

        self.logger.info(
            f"VALID ENDPOINTS = "
            f"{best_result['valid_count']}/28"
        )

        self.logger.info(
            f"TOTAL COLLISION-FREE IK = "
            f"{best_result['total_free']}"
        )

        self.print_detailed_result(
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
                "A common side-suction orientation "
                "is feasible for all 28 endpoints."
            )

        else:

            self.logger.warning(
                "No single roll orientation "
                "solved all 28 endpoints."
            )

        self.logger.info(
            "Suction-axis roll search completed."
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

    search = (
        SuctionAxisRollSearch()
    )

    search.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
