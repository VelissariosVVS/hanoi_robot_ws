import copy
import math
import os

import numpy as np
import rclpy

from moveit.planning import MoveItPy

from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import (
    get_package_share_directory,
)

from hanoi_manipulation.scene_geometry import (
    create_initial_environment,
)

from hanoi_manipulation.pose_utils import (
    transform_to_pose,
)


# =========================================================
# MoveIt configuration
# =========================================================

PLANNING_GROUP = "arm"
TIP_LINK = "tool0"

IK_ATTEMPTS_PER_POSE = 10


# =========================================================
# Hanoi geometry
# =========================================================

TABLE_TOP_Z = -0.025

PEG_X = 0.250

PEG_Y = {
    "p1": -0.150,
    "p2": 0.000,
    "p3": 0.150,
}

DISK_HEIGHT = 0.020

DISK_RADIUS = {
    "disk_1": 0.060,
    "disk_2": 0.050,
    "disk_3": 0.040,
}

SIDE_CLEARANCE = 0.010


# =========================================================
# Hanoi solution
# =========================================================

HANOI_MOVES = [
    ("disk_3", "p1", "p3"),
    ("disk_2", "p1", "p2"),
    ("disk_3", "p3", "p2"),
    ("disk_1", "p1", "p3"),
    ("disk_3", "p2", "p1"),
    ("disk_2", "p2", "p3"),
    ("disk_3", "p1", "p3"),
]


# =========================================================
# Search configuration
# =========================================================
#
# Search only around the best canonical orientation:
#
#   roll  = 180 deg
#   pitch =   0 deg
#   yaw   =   0 deg
#
# Offsets:
#
#   -45, -30, -15, 0, +15, +30, +45
#
# =========================================================

BASE_ROLL_DEG = 180.0
BASE_PITCH_DEG = 0.0
BASE_YAW_DEG = 0.0

ANGLE_OFFSETS_DEG = [
    -45.0,
    -30.0,
    -15.0,
    0.0,
    15.0,
    30.0,
    45.0,
]

PEGS_TO_SEARCH = [
    "p1",
    "p3",
]


# =========================================================
# Rotation helpers
# =========================================================

def rotation_x(angle):
    c = math.cos(angle)
    s = math.sin(angle)

    return np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, c, -s],
            [0.0, s, c],
        ],
        dtype=float,
    )


def rotation_y(angle):
    c = math.cos(angle)
    s = math.sin(angle)

    return np.array(
        [
            [c, 0.0, s],
            [0.0, 1.0, 0.0],
            [-s, 0.0, c],
        ],
        dtype=float,
    )


def rotation_z(angle):
    c = math.cos(angle)
    s = math.sin(angle)

    return np.array(
        [
            [c, -s, 0.0],
            [s, c, 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def rpy_to_rotation(
    roll,
    pitch,
    yaw,
):
    """
    Convention:

        R = Rz(yaw) Ry(pitch) Rx(roll)
    """

    return (
        rotation_z(yaw)
        @ rotation_y(pitch)
        @ rotation_x(roll)
    )


def make_transform(
    rotation,
    position,
):
    transform = np.eye(
        4,
        dtype=float,
    )

    transform[
        0:3,
        0:3,
    ] = rotation

    transform[
        0:3,
        3,
    ] = np.asarray(
        position,
        dtype=float,
    )

    return transform


# =========================================================
# Task geometry
# =========================================================

def disk_center_z(level):

    return (
        TABLE_TOP_Z
        + DISK_HEIGHT / 2.0
        + level * DISK_HEIGHT
    )


def tool_contact_position(
    disk_name,
    peg_name,
    level,
):

    radius = DISK_RADIUS[
        disk_name
    ]

    x = (
        PEG_X
        - radius
        - SIDE_CLEARANCE
    )

    y = PEG_Y[
        peg_name
    ]

    z = disk_center_z(
        level
    )

    return np.array(
        [
            x,
            y,
            z,
        ],
        dtype=float,
    )


# =========================================================
# Unique physical poses per peg
# =========================================================

def generate_unique_peg_tasks():

    stacks = {
        "p1": [
            "disk_1",
            "disk_2",
            "disk_3",
        ],
        "p2": [],
        "p3": [],
    }

    tasks_by_peg = {
        "p1": {},
        "p2": {},
        "p3": {},
    }

    for move_index, (
        disk_name,
        source_peg,
        destination_peg,
    ) in enumerate(
        HANOI_MOVES,
        start=1,
    ):

        source_stack = stacks[
            source_peg
        ]

        destination_stack = stacks[
            destination_peg
        ]

        if (
            not source_stack
            or source_stack[-1] != disk_name
        ):

            raise RuntimeError(
                f"Invalid Hanoi state at move "
                f"{move_index}."
            )

        source_level = (
            len(source_stack) - 1
        )

        destination_level = len(
            destination_stack
        )

        source_key = (
            disk_name,
            source_level,
        )

        destination_key = (
            disk_name,
            destination_level,
        )

        if (
            source_key
            not in tasks_by_peg[
                source_peg
            ]
        ):

            tasks_by_peg[
                source_peg
            ][
                source_key
            ] = {
                "disk": disk_name,
                "peg": source_peg,
                "level": source_level,
                "position": (
                    tool_contact_position(
                        disk_name,
                        source_peg,
                        source_level,
                    )
                ),
            }

        if (
            destination_key
            not in tasks_by_peg[
                destination_peg
            ]
        ):

            tasks_by_peg[
                destination_peg
            ][
                destination_key
            ] = {
                "disk": disk_name,
                "peg": destination_peg,
                "level": destination_level,
                "position": (
                    tool_contact_position(
                        disk_name,
                        destination_peg,
                        destination_level,
                    )
                ),
            }

        source_stack.pop()

        destination_stack.append(
            disk_name
        )

    return {
        peg_name: list(
            task_dictionary.values()
        )
        for (
            peg_name,
            task_dictionary
        ) in tasks_by_peg.items()
    }


# =========================================================
# Generate local non-canonical orientations
# =========================================================

def generate_local_orientations():

    candidates = []

    index = 0

    for roll_offset in (
        ANGLE_OFFSETS_DEG
    ):

        for pitch_offset in (
            ANGLE_OFFSETS_DEG
        ):

            for yaw_offset in (
                ANGLE_OFFSETS_DEG
            ):

                index += 1

                roll_deg = (
                    BASE_ROLL_DEG
                    + roll_offset
                )

                pitch_deg = (
                    BASE_PITCH_DEG
                    + pitch_offset
                )

                yaw_deg = (
                    BASE_YAW_DEG
                    + yaw_offset
                )

                roll = math.radians(
                    roll_deg
                )

                pitch = math.radians(
                    pitch_deg
                )

                yaw = math.radians(
                    yaw_deg
                )

                rotation = (
                    rpy_to_rotation(
                        roll,
                        pitch,
                        yaw,
                    )
                )

                distance_from_base = (
                    abs(roll_offset)
                    + abs(pitch_offset)
                    + abs(yaw_offset)
                )

                candidates.append(
                    {
                        "index": index,
                        "roll_deg": roll_deg,
                        "pitch_deg": pitch_deg,
                        "yaw_deg": yaw_deg,
                        "roll_offset": roll_offset,
                        "pitch_offset": pitch_offset,
                        "yaw_offset": yaw_offset,
                        "distance": (
                            distance_from_base
                        ),
                        "rotation": rotation,
                    }
                )

    return candidates


# =========================================================
# Search class
# =========================================================

class FinePegOrientationSearch:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "fine_peg_orientation_search"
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
                "fine_peg_orientation_search_moveit_py"
            ),
            config_dict=moveit_config,
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        self.logger.info(
            "Fine per-peg orientation search "
            "initialized."
        )

    # =====================================================
    # Static Planning Scene
    # =====================================================

    def load_static_environment(self):

        all_objects = (
            create_initial_environment()
        )

        static_objects = [
            collision_object
            for collision_object
            in all_objects
            if not collision_object.id.startswith(
                "disk_"
            )
        ]

        with (
            self.planning_scene_monitor.read_write()
            as scene
        ):

            scene.remove_all_collision_objects()

            for collision_object in (
                static_objects
            ):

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
        rotation,
        task,
    ):

        target_transform = (
            make_transform(
                rotation,
                task["position"],
            )
        )

        target_pose = transform_to_pose(
            target_transform
        )

        ik_count = 0
        free_count = 0

        for attempt in range(
            IK_ATTEMPTS_PER_POSE
        ):

            candidate_state = (
                copy.deepcopy(
                    seed_state
                )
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
    # Search one peg
    # =====================================================

    def search_peg(
        self,
        peg_name,
        tasks,
        candidates,
        seed_state,
    ):

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"FINE SEARCH FOR {peg_name}"
        )

        self.logger.info(
            "======================================"
        )

        results = []

        for candidate in candidates:

            valid_pose_count = 0
            total_ik = 0
            total_free = 0

            task_results = []

            for task in tasks:

                (
                    ik_count,
                    free_count,
                ) = self.test_pose(
                    seed_state,
                    candidate[
                        "rotation"
                    ],
                    task,
                )

                valid = (
                    free_count > 0
                )

                if valid:

                    valid_pose_count += 1

                total_ik += ik_count
                total_free += free_count

                task_results.append(
                    {
                        "disk": task[
                            "disk"
                        ],
                        "level": task[
                            "level"
                        ],
                        "ik": ik_count,
                        "free": free_count,
                        "valid": valid,
                    }
                )

            fully_valid = (
                valid_pose_count
                == len(tasks)
            )

            result = {
                **candidate,
                "peg": peg_name,
                "valid_pose_count": (
                    valid_pose_count
                ),
                "total_pose_count": (
                    len(tasks)
                ),
                "total_ik": total_ik,
                "total_free": total_free,
                "fully_valid": fully_valid,
                "task_results": task_results,
            }

            results.append(
                result
            )

            if fully_valid:

                self.logger.info(
                    f"{peg_name}: FULLY VALID -> "
                    f"RPY="
                    f"("
                    f"{candidate['roll_deg']:.0f}, "
                    f"{candidate['pitch_deg']:.0f}, "
                    f"{candidate['yaw_deg']:.0f}"
                    f") | "
                    f"free={total_free}"
                )

        # Prefer:
        #
        # 1. fully valid
        # 2. more valid poses
        # 3. more collision-free IK
        # 4. more IK
        # 5. smaller angular change from base
        #

        results.sort(
            key=lambda result: (
                result[
                    "fully_valid"
                ],
                result[
                    "valid_pose_count"
                ],
                result[
                    "total_free"
                ],
                result[
                    "total_ik"
                ],
                -result[
                    "distance"
                ],
            ),
            reverse=True,
        )

        return results

    # =====================================================
    # Run
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "FINE NON-CANONICAL "
            "PER-PEG ORIENTATION SEARCH"
        )

        self.logger.info(
            "======================================"
        )

        self.load_static_environment()

        seed_state = (
            self.get_seed_state()
        )

        tasks_by_peg = (
            generate_unique_peg_tasks()
        )

        candidates = (
            generate_local_orientations()
        )

        self.logger.info(
            f"Generated "
            f"{len(candidates)} "
            "local orientations."
        )

        all_results = {}

        for peg_name in (
            PEGS_TO_SEARCH
        ):

            results = self.search_peg(
                peg_name,
                tasks_by_peg[
                    peg_name
                ],
                candidates,
                seed_state,
            )

            all_results[
                peg_name
            ] = results

        # =================================================
        # Summary
        # =================================================

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "FINE SEARCH SUMMARY"
        )

        self.logger.info(
            "======================================"
        )

        for peg_name in (
            PEGS_TO_SEARCH
        ):

            self.logger.info("")
            self.logger.info(
                f"===== {peg_name} ====="
            )

            results = all_results[
                peg_name
            ]

            for rank, result in enumerate(
                results[:10],
                start=1,
            ):

                status = (
                    "FULLY VALID"
                    if result[
                        "fully_valid"
                    ]
                    else "NOT FULLY VALID"
                )

                self.logger.info(
                    f"Rank #{rank}: "
                    f"{status}"
                )

                self.logger.info(
                    "  RPY deg = "
                    f"("
                    f"{result['roll_deg']:.0f}, "
                    f"{result['pitch_deg']:.0f}, "
                    f"{result['yaw_deg']:.0f}"
                    f")"
                )

                self.logger.info(
                    f"  Valid poses = "
                    f"{result['valid_pose_count']}/"
                    f"{result['total_pose_count']}"
                )

                self.logger.info(
                    f"  Total IK = "
                    f"{result['total_ik']}"
                )

                self.logger.info(
                    f"  Collision-free IK = "
                    f"{result['total_free']}"
                )

                self.logger.info(
                    f"  Angular offset score = "
                    f"{result['distance']:.0f} deg"
                )

                for task_result in (
                    result[
                        "task_results"
                    ]
                ):

                    status_task = (
                        "VALID"
                        if task_result[
                            "valid"
                        ]
                        else "INVALID"
                    )

                    self.logger.info(
                        f"    "
                        f"{task_result['disk']} "
                        f"L{task_result['level']}: "
                        f"{status_task} "
                        f"(IK="
                        f"{task_result['ik']}, "
                        f"free="
                        f"{task_result['free']})"
                    )

            fully_valid_results = [
                result
                for result in results
                if result[
                    "fully_valid"
                ]
            ]

            self.logger.info("")

            if fully_valid_results:

                best = (
                    fully_valid_results[0]
                )

                self.logger.info(
                    f"BEST FULLY VALID "
                    f"ORIENTATION FOR "
                    f"{peg_name}:"
                )

                self.logger.info(
                    "  RPY deg = "
                    f"("
                    f"{best['roll_deg']:.0f}, "
                    f"{best['pitch_deg']:.0f}, "
                    f"{best['yaw_deg']:.0f}"
                    f")"
                )

            else:

                self.logger.warning(
                    f"No fully valid local "
                    f"orientation found for "
                    f"{peg_name}."
                )

        self.logger.info("")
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
        FinePegOrientationSearch()
    )

    search.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()

