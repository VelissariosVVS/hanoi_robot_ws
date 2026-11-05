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

IK_ATTEMPTS = 20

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
# Safe-transfer geometry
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
# Orientation
# =========================================================

def get_side_suction_rotation(
    roll_deg,
):
    """
    Keep the suction axis fixed:

        tool +Z -> base +X

    while rotating the wrist around that axis.

    R = Ry(+90 deg) * Rz(phi)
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
# Geometry helpers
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
        get_side_suction_rotation(
            roll_deg
        ),
    )


def get_safe_pose(
    disk_name,
    peg_name,
    roll_deg,
):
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
        get_side_suction_rotation(
            roll_deg
        ),
    )


# =========================================================
# Diagnostic
# =========================================================

class PerMoveRollSearch:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "per_move_roll_search"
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
                "per_move_roll_search_moveit_py"
            ),
            config_dict=moveit_config,
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        self.logger.info(
            "Per-move suction-roll search initialized."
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
            for collision_object in collision_objects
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
    ):

        target_pose = transform_to_pose(
            target_transform
        )

        ik_count = 0
        free_count = 0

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

            if not in_collision:

                free_count += 1

        return (
            ik_count,
            free_count,
        )

    # =====================================================
    # Build logical move specifications
    # =====================================================

    def build_moves(self):

        stacks = {
            "peg_1": [
                "disk_1",
                "disk_2",
                "disk_3",
            ],
            "peg_2": [],
            "peg_3": [],
        }

        moves = []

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

            moves.append(
                {
                    "move": move_number,
                    "disk": disk_name,
                    "source_peg": source_peg,
                    "source_level": source_level,
                    "destination_peg": destination_peg,
                    "destination_level": destination_level,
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

        return moves

    # =====================================================
    # Evaluate one roll for one move
    # =====================================================

    def evaluate_move_roll(
        self,
        seed_state,
        move_spec,
        roll_deg,
    ):

        disk_name = (
            move_spec[
                "disk"
            ]
        )

        source_peg = (
            move_spec[
                "source_peg"
            ]
        )

        source_level = (
            move_spec[
                "source_level"
            ]
        )

        destination_peg = (
            move_spec[
                "destination_peg"
            ]
        )

        destination_level = (
            move_spec[
                "destination_level"
            ]
        )

        poses = [
            (
                "GRASP",
                get_contact_pose(
                    disk_name,
                    source_peg,
                    source_level,
                    roll_deg,
                ),
            ),
            (
                "LIFT",
                get_safe_pose(
                    disk_name,
                    source_peg,
                    roll_deg,
                ),
            ),
            (
                "TRANSFER",
                get_safe_pose(
                    disk_name,
                    destination_peg,
                    roll_deg,
                ),
            ),
            (
                "PLACE",
                get_contact_pose(
                    disk_name,
                    destination_peg,
                    destination_level,
                    roll_deg,
                ),
            ),
        ]

        endpoint_results = []

        all_valid = True
        total_free = 0
        minimum_free = None
        total_ik = 0

        for phase, pose in poses:

            (
                ik_count,
                free_count,
            ) = self.test_pose(
                seed_state,
                pose,
            )

            valid = (
                free_count > 0
            )

            if not valid:

                all_valid = False

            total_free += free_count
            total_ik += ik_count

            if minimum_free is None:

                minimum_free = (
                    free_count
                )

            else:

                minimum_free = min(
                    minimum_free,
                    free_count,
                )

            endpoint_results.append(
                {
                    "phase": phase,
                    "ik": ik_count,
                    "free": free_count,
                    "valid": valid,
                }
            )

        return {
            "roll_deg": roll_deg,
            "all_valid": all_valid,
            "minimum_free": minimum_free,
            "total_free": total_free,
            "total_ik": total_ik,
            "endpoint_results": endpoint_results,
        }

    # =====================================================
    # Ranking
    # =====================================================

    def roll_ranking_key(
        self,
        result,
    ):

        return (
            result[
                "all_valid"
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
        )

    # =====================================================
    # Run
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "PER-MOVE SUCTION-ROLL SEARCH"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "One constant roll is required "
            "for all four endpoints of each move."
        )

        self.logger.info(
            f"Safe disk-centre z = "
            f"{SAFE_DISK_CENTER_Z:.3f} m"
        )

        self.logger.info(
            f"Roll resolution = 15 deg"
        )

        self.logger.info(
            f"IK attempts per endpoint = "
            f"{IK_ATTEMPTS}"
        )

        self.load_static_environment()

        seed_state = (
            self.get_seed_state()
        )

        moves = (
            self.build_moves()
        )

        final_results = []

        for move_spec in moves:

            move_number = (
                move_spec[
                    "move"
                ]
            )

            disk_name = (
                move_spec[
                    "disk"
                ]
            )

            source_peg = (
                move_spec[
                    "source_peg"
                ]
            )

            destination_peg = (
                move_spec[
                    "destination_peg"
                ]
            )

            self.logger.info("")
            self.logger.info(
                "======================================"
            )

            self.logger.info(
                f"MOVE {move_number}: "
                f"{disk_name} "
                f"{source_peg} -> "
                f"{destination_peg}"
            )

            self.logger.info(
                "======================================"
            )

            roll_results = []

            for roll_deg in (
                ROLL_DEGREES
            ):

                result = (
                    self.evaluate_move_roll(
                        seed_state,
                        move_spec,
                        roll_deg,
                    )
                )

                roll_results.append(
                    result
                )

                status = (
                    "PASS"
                    if result[
                        "all_valid"
                    ]
                    else
                    "FAIL"
                )

                phases = []

                for endpoint in (
                    result[
                        "endpoint_results"
                    ]
                ):

                    phases.append(
                        f"{endpoint['phase']}="
                        f"{endpoint['free']}"
                    )

                self.logger.info(
                    f"roll={roll_deg:+4d} deg | "
                    f"{status} | "
                    + ", ".join(
                        phases
                    )
                )

            ranked = sorted(
                roll_results,
                key=self.roll_ranking_key,
                reverse=True,
            )

            feasible = [
                result
                for result in ranked
                if result[
                    "all_valid"
                ]
            ]

            if feasible:

                best = feasible[
                    0
                ]

                self.logger.info("")
                self.logger.info(
                    f"MOVE {move_number} PASSED."
                )

                self.logger.info(
                    f"Best roll = "
                    f"{best['roll_deg']:+d} deg"
                )

                self.logger.info(
                    f"Minimum collision-free "
                    f"solutions across endpoints = "
                    f"{best['minimum_free']}"
                )

                self.logger.info(
                    f"Total collision-free IK = "
                    f"{best['total_free']}"
                )

                feasible_rolls = [
                    result[
                        "roll_deg"
                    ]
                    for result in feasible
                ]

                self.logger.info(
                    "Feasible rolls: "
                    + ", ".join(
                        f"{roll:+d}"
                        for roll in feasible_rolls
                    )
                )

                final_results.append(
                    {
                        "move": move_number,
                        "disk": disk_name,
                        "source": source_peg,
                        "destination": destination_peg,
                        "success": True,
                        "best_roll": best[
                            "roll_deg"
                        ],
                        "minimum_free": best[
                            "minimum_free"
                        ],
                        "total_free": best[
                            "total_free"
                        ],
                        "feasible_rolls": (
                            feasible_rolls
                        ),
                    }
                )

            else:

                best = ranked[
                    0
                ]

                self.logger.warning(
                    f"MOVE {move_number} FAILED: "
                    "no common roll solved all "
                    "four endpoints."
                )

                final_results.append(
                    {
                        "move": move_number,
                        "disk": disk_name,
                        "source": source_peg,
                        "destination": destination_peg,
                        "success": False,
                        "best_roll": best[
                            "roll_deg"
                        ],
                        "minimum_free": best[
                            "minimum_free"
                        ],
                        "total_free": best[
                            "total_free"
                        ],
                        "endpoint_results": best[
                            "endpoint_results"
                        ],
                    }
                )

        # =================================================
        # Final summary
        # =================================================

        self.logger.info("")
        self.logger.info(
            "######################################"
        )

        self.logger.info(
            "PER-MOVE ROLL SEARCH SUMMARY"
        )

        self.logger.info(
            "######################################"
        )

        successful_moves = 0

        for result in final_results:

            if result[
                "success"
            ]:

                successful_moves += 1

                self.logger.info(
                    f"Move {result['move']} | "
                    f"{result['disk']} | "
                    f"{result['source']} -> "
                    f"{result['destination']} | "
                    f"PASS | "
                    f"best_roll="
                    f"{result['best_roll']:+d} deg | "
                    f"min_free="
                    f"{result['minimum_free']} | "
                    f"feasible="
                    + ",".join(
                        f"{roll:+d}"
                        for roll
                        in result[
                            "feasible_rolls"
                        ]
                    )
                )

            else:

                phase_text = []

                for endpoint in (
                    result[
                        "endpoint_results"
                    ]
                ):

                    phase_text.append(
                        f"{endpoint['phase']}="
                        f"{endpoint['free']}"
                    )

                self.logger.warning(
                    f"Move {result['move']} | "
                    f"{result['disk']} | "
                    f"{result['source']} -> "
                    f"{result['destination']} | "
                    f"FAIL | "
                    f"best_roll="
                    f"{result['best_roll']:+d} deg | "
                    + ", ".join(
                        phase_text
                    )
                )

        self.logger.info("")
        self.logger.info(
            f"MOVES WITH COMMON ROLL: "
            f"{successful_moves}/7"
        )

        if successful_moves == 7:

            self.logger.info(
                "Every Hanoi move has at least "
                "one internally consistent "
                "side-suction roll."
            )

        else:

            self.logger.warning(
                "At least one move still lacks "
                "a common roll orientation."
            )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Search completed."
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
        PerMoveRollSearch()
    )

    search.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
