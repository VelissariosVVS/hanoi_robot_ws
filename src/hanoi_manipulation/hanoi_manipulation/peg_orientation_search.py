import copy
import itertools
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

IK_ATTEMPTS_PER_POSE = 25


# =========================================================
# Current Hanoi geometry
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
# Complete 3-disk Hanoi solution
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
# Basic transform helpers
# =========================================================

def make_transform(
    rotation,
    position,
):
    """
    Construct a 4x4 homogeneous transform.

    rotation:
        3x3 rotation matrix.

    position:
        xyz vector.
    """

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


def rotation_matrix_to_rpy(
    rotation,
):
    """
    Convert a rotation matrix to roll, pitch, yaw.

    Convention:

        R = Rz(yaw) Ry(pitch) Rx(roll)

    Angles returned in radians.
    """

    sy = math.sqrt(
        rotation[0, 0] ** 2
        + rotation[1, 0] ** 2
    )

    singular = sy < 1e-8

    if not singular:

        roll = math.atan2(
            rotation[2, 1],
            rotation[2, 2],
        )

        pitch = math.atan2(
            -rotation[2, 0],
            sy,
        )

        yaw = math.atan2(
            rotation[1, 0],
            rotation[0, 0],
        )

    else:

        roll = math.atan2(
            -rotation[1, 2],
            rotation[1, 1],
        )

        pitch = math.atan2(
            -rotation[2, 0],
            sy,
        )

        yaw = 0.0

    return (
        roll,
        pitch,
        yaw,
    )


# =========================================================
# Canonical orientation generation
# =========================================================

def generate_canonical_rotations():
    """
    Generate the 24 proper axis-aligned rotations.

    These are all signed permutation matrices with:

        det(R) = +1

    They correspond to the 24 rotational symmetries
    of a cube.
    """

    rotations = []

    basis = np.eye(
        3,
        dtype=float,
    )

    for permutation in itertools.permutations(
        range(3)
    ):

        permuted_basis = basis[
            :,
            permutation,
        ]

        for signs in itertools.product(
            [-1.0, 1.0],
            repeat=3,
        ):

            rotation = (
                permuted_basis
                @ np.diag(signs)
            )

            if np.isclose(
                np.linalg.det(rotation),
                1.0,
            ):

                rotations.append(
                    rotation
                )

    unique_rotations = []

    for rotation in rotations:

        already_present = any(
            np.allclose(
                rotation,
                existing,
            )
            for existing
            in unique_rotations
        )

        if not already_present:

            unique_rotations.append(
                rotation
            )

    return unique_rotations


# =========================================================
# Task geometry
# =========================================================

def disk_center_z(
    level,
):
    """
    Center height of a disk at stack level.

    level 0:
        disk directly on table.

    level 1:
        one disk underneath.

    level 2:
        two disks underneath.
    """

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
    """
    Contact TCP position for the side-grasp convention.

    Current geometry:

        disk center x = PEG_X

    The tool approaches from negative X, therefore:

        tool_x =
            PEG_X
            - disk_radius
            - SIDE_CLEARANCE
    """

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
# Generate all physical contact poses actually required
# =========================================================

def generate_unique_peg_tasks():
    """
    Simulate the Hanoi solution and extract every unique
    physical disk contact pose needed at each peg.

    A PLACE pose and a later GRASP pose may be physically
    identical.

    Example:

        disk_3 at p3 level 0

    appears first as a PLACE and later as a GRASP.

    For orientation feasibility this is one physical pose,
    so it is tested only once.
    """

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

        if not source_stack:

            raise RuntimeError(
                f"Move {move_index}: "
                f"{source_peg} is empty."
            )

        if source_stack[-1] != disk_name:

            raise RuntimeError(
                f"Move {move_index}: "
                f"{disk_name} is not on top "
                f"of {source_peg}."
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
                "uses": [],
            }

        tasks_by_peg[
            source_peg
        ][
            source_key
        ][
            "uses"
        ].append(
            f"Move {move_index} GRASP"
        )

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
                "uses": [],
            }

        tasks_by_peg[
            destination_peg
        ][
            destination_key
        ][
            "uses"
        ].append(
            f"Move {move_index} PLACE"
        )

        source_stack.pop()

        destination_stack.append(
            disk_name
        )

    final_tasks = {}

    for peg_name, task_dictionary in (
        tasks_by_peg.items()
    ):

        final_tasks[
            peg_name
        ] = list(
            task_dictionary.values()
        )

    return final_tasks


# =========================================================
# Per-peg orientation search
# =========================================================

class PegOrientationSearch:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "peg_orientation_search"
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
                "peg_orientation_search_moveit_py"
            ),
            config_dict=moveit_config,
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        self.logger.info(
            "Per-peg orientation search initialized."
        )

    # =====================================================
    # Static environment
    # =====================================================

    def load_static_environment(self):
        """
        Load:

            table
            peg_1
            peg_2
            peg_3

        Disks are intentionally excluded.

        This isolates bare-arm reachability and collision
        feasibility for each required task contact pose.

        Attached-disk collision checking will happen later
        in the complete manipulation planner.
        """

        self.logger.info(
            "Loading static Hanoi environment "
            "(table + pegs only)..."
        )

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

            for collision_object in static_objects:

                scene.apply_collision_object(
                    collision_object
                )

                self.logger.info(
                    f"Applied collision object: "
                    f"{collision_object.id}"
                )

            scene.current_state.update()

        self.logger.info(
            "Static environment loaded."
        )

    # =====================================================
    # Initial RobotState seed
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
    # Test one full 6-DoF task pose
    # =====================================================

    def test_task_pose(
        self,
        seed_state,
        rotation,
        task,
    ):
        """
        Return:

            IK solution count
            collision-free IK solution count
        """

        target_transform = make_transform(
            rotation,
            task["position"],
        )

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
    # Search one peg
    # =====================================================

    def search_peg(
        self,
        peg_name,
        tasks,
        rotations,
        seed_state,
    ):

        self.logger.info("")
        self.logger.info(
            "######################################"
        )

        self.logger.info(
            f"SEARCHING ORIENTATION FOR {peg_name}"
        )

        self.logger.info(
            "######################################"
        )

        self.logger.info(
            f"{peg_name} has "
            f"{len(tasks)} unique physical "
            "task contact poses."
        )

        for task_index, task in enumerate(
            tasks,
            start=1,
        ):

            position = task[
                "position"
            ]

            uses = ", ".join(
                task["uses"]
            )

            self.logger.info(
                f"Task #{task_index}: "
                f"{task['disk']} "
                f"L{task['level']} "
                f"at "
                f"("
                f"{position[0]:.3f}, "
                f"{position[1]:.3f}, "
                f"{position[2]:.3f}"
                f") "
                f"[{uses}]"
            )

        results = []

        for orientation_index, rotation in enumerate(
            rotations,
            start=1,
        ):

            (
                roll,
                pitch,
                yaw,
            ) = rotation_matrix_to_rpy(
                rotation
            )

            rpy_degrees = (
                math.degrees(roll),
                math.degrees(pitch),
                math.degrees(yaw),
            )

            self.logger.info("")
            self.logger.info(
                "--------------------------------------"
            )

            self.logger.info(
                f"{peg_name} ORIENTATION "
                f"#{orientation_index}"
            )

            self.logger.info(
                "RPY deg = "
                f"("
                f"{rpy_degrees[0]:.0f}, "
                f"{rpy_degrees[1]:.0f}, "
                f"{rpy_degrees[2]:.0f}"
                f")"
            )

            valid_pose_count = 0
            total_ik = 0
            total_free = 0

            task_results = []

            for task in tasks:

                (
                    ik_count,
                    free_count,
                ) = self.test_task_pose(
                    seed_state,
                    rotation,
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
                        "task": task,
                        "ik": ik_count,
                        "free": free_count,
                        "valid": valid,
                    }
                )

                status = (
                    "VALID"
                    if valid
                    else "INVALID"
                )

                self.logger.info(
                    f"{task['disk']} "
                    f"L{task['level']}: "
                    f"{status} "
                    f"(IK={ik_count}, "
                    f"free={free_count})"
                )

            fully_valid = (
                valid_pose_count
                == len(tasks)
            )

            results.append(
                {
                    "peg": peg_name,
                    "index": orientation_index,
                    "rotation": rotation,
                    "rpy_degrees": rpy_degrees,
                    "valid_poses": (
                        valid_pose_count
                    ),
                    "total_poses": len(tasks),
                    "total_ik": total_ik,
                    "total_free": total_free,
                    "fully_valid": fully_valid,
                    "task_results": task_results,
                }
            )

            if fully_valid:

                self.logger.info(
                    f"{peg_name}: "
                    "FULLY VALID ORIENTATION"
                )

            else:

                self.logger.info(
                    f"{peg_name}: "
                    f"{valid_pose_count}/"
                    f"{len(tasks)} "
                    "poses valid"
                )

        results.sort(
            key=lambda result: (
                result["fully_valid"],
                result["valid_poses"],
                result["total_free"],
                result["total_ik"],
            ),
            reverse=True,
        )

        return results

    # =====================================================
    # Full test
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "PER-PEG MANIPULATION "
            "ORIENTATION SEARCH"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Goal:"
        )

        self.logger.info(
            "Find one fixed full-pose orientation "
            "for each individual Hanoi peg."
        )

        self.logger.info(
            "The chosen orientation for a peg must "
            "work for every disk/level contact pose "
            "required at that peg."
        )

        self.load_static_environment()

        seed_state = (
            self.get_seed_state()
        )

        rotations = (
            generate_canonical_rotations()
        )

        tasks_by_peg = (
            generate_unique_peg_tasks()
        )

        self.logger.info(
            f"Generated {len(rotations)} "
            "canonical orientations."
        )

        all_results = {}

        for peg_name in [
            "p1",
            "p2",
            "p3",
        ]:

            results = self.search_peg(
                peg_name,
                tasks_by_peg[
                    peg_name
                ],
                rotations,
                seed_state,
            )

            all_results[
                peg_name
            ] = results

        # =================================================
        # Final summaries
        # =================================================

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "PER-PEG ORIENTATION SEARCH SUMMARY"
        )

        self.logger.info(
            "======================================"
        )

        selected_orientations = {}

        for peg_name in [
            "p1",
            "p2",
            "p3",
        ]:

            results = all_results[
                peg_name
            ]

            self.logger.info("")
            self.logger.info(
                f"===== {peg_name} RANKING ====="
            )

            for rank, result in enumerate(
                results,
                start=1,
            ):

                rpy = result[
                    "rpy_degrees"
                ]

                status = (
                    "FULLY VALID"
                    if result["fully_valid"]
                    else "NOT FULLY VALID"
                )

                self.logger.info(
                    f"Rank #{rank}: "
                    f"orientation "
                    f"#{result['index']} -> "
                    f"{status}"
                )

                self.logger.info(
                    "  RPY deg = "
                    f"("
                    f"{rpy[0]:.0f}, "
                    f"{rpy[1]:.0f}, "
                    f"{rpy[2]:.0f}"
                    f")"
                )

                self.logger.info(
                    f"  Valid poses: "
                    f"{result['valid_poses']}/"
                    f"{result['total_poses']}"
                )

                self.logger.info(
                    f"  Total IK solutions: "
                    f"{result['total_ik']}"
                )

                self.logger.info(
                    f"  Total collision-free IK: "
                    f"{result['total_free']}"
                )

            fully_valid_results = [
                result
                for result in results
                if result["fully_valid"]
            ]

            if fully_valid_results:

                best = (
                    fully_valid_results[0]
                )

                selected_orientations[
                    peg_name
                ] = best

                rpy = best[
                    "rpy_degrees"
                ]

                self.logger.info("")
                self.logger.info(
                    f"BEST VALID ORIENTATION "
                    f"FOR {peg_name}:"
                )

                self.logger.info(
                    f"  orientation "
                    f"#{best['index']}"
                )

                self.logger.info(
                    "  RPY deg = "
                    f"("
                    f"{rpy[0]:.0f}, "
                    f"{rpy[1]:.0f}, "
                    f"{rpy[2]:.0f}"
                    f")"
                )

            else:

                self.logger.warning("")
                self.logger.warning(
                    f"NO canonical orientation is "
                    f"fully valid for {peg_name}."
                )

        # =================================================
        # Overall result
        # =================================================

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "FINAL PER-PEG RESULT"
        )

        self.logger.info(
            "======================================"
        )

        all_pegs_solved = (
            len(selected_orientations)
            == 3
        )

        if all_pegs_solved:

            self.logger.info(
                "A fully valid canonical orientation "
                "was found for every peg."
            )

            for peg_name in [
                "p1",
                "p2",
                "p3",
            ]:

                result = (
                    selected_orientations[
                        peg_name
                    ]
                )

                rpy = result[
                    "rpy_degrees"
                ]

                self.logger.info(
                    f"{peg_name}: "
                    f"orientation "
                    f"#{result['index']} | "
                    f"RPY = "
                    f"("
                    f"{rpy[0]:.0f}, "
                    f"{rpy[1]:.0f}, "
                    f"{rpy[2]:.0f}"
                    f")"
                )

            self.logger.info(
                "These are candidate per-peg "
                "manipulation orientations."
            )

            self.logger.info(
                "They must still be validated "
                "with attached disks and complete "
                "planned trajectories."
            )

        else:

            self.logger.warning(
                "At least one peg still has no "
                "fully valid canonical orientation."
            )

            self.logger.warning(
                "Do not commit final peg "
                "orientations yet."
            )

            self.logger.warning(
                "The next step should perform a "
                "finer non-canonical search only "
                "for the unresolved peg(s)."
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
        PegOrientationSearch()
    )

    search.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
