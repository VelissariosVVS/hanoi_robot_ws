import itertools
import math
import os
import copy

import numpy as np
import rclpy

from moveit.planning import MoveItPy

from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory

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
# Hanoi task geometry
# =========================================================
#
# These values intentionally mirror the current Hanoi
# simulation geometry.
#
# This script is diagnostic. It does not modify the
# robot model or task geometry.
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
# Actual 3-disk Towers of Hanoi solution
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
# Transform helpers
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
        iterable (x, y, z).
    """

    T = np.eye(
        4,
        dtype=float,
    )

    T[
        0:3,
        0:3,
    ] = rotation

    T[
        0:3,
        3,
    ] = np.asarray(
        position,
        dtype=float,
    )

    return T


def rotation_matrix_to_rpy(
    rotation,
):
    """
    Convert a 3x3 rotation matrix to roll, pitch,
    yaw using the convention:

        R = Rz(yaw) Ry(pitch) Rx(roll)

    Returned angles are in radians.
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

    Each matrix is a signed permutation matrix with:

        det(R) = +1

    These are the 24 rotational symmetries of a cube.

    They include the currently used orientation:

        RPY = (0, 180, 180) degrees
    """

    rotations = []

    basis = np.eye(
        3,
        dtype=float,
    )

    for permutation in itertools.permutations(
        range(3)
    ):

        permuted = basis[
            :,
            permutation,
        ]

        for signs in itertools.product(
            [-1.0, 1.0],
            repeat=3,
        ):

            rotation = (
                permuted
                @ np.diag(signs)
            )

            determinant = np.linalg.det(
                rotation
            )

            if np.isclose(
                determinant,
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
# Hanoi endpoint generation
# =========================================================

def disk_center_z(
    level,
):
    """
    Return disk center Z for a stack level.

    level = 0:
        disk directly on the table.

    level = 1:
        one disk underneath.

    level = 2:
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
    Compute the desired tool0 contact position.

    The disk center is:

        x = PEG_X
        y = PEG_Y[peg]
        z = level-dependent

    The tool approaches from the negative-X side.

    tool_x:

        PEG_X
        - disk radius
        - side clearance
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


def generate_hanoi_endpoints():
    """
    Simulate the logical Hanoi stacks and generate
    the actual grasp and place/detach endpoints used
    by the seven-move solution.

    Stack representation:

        bottom -> top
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

    endpoints = []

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

        grasp_position = (
            tool_contact_position(
                disk_name,
                source_peg,
                source_level,
            )
        )

        place_position = (
            tool_contact_position(
                disk_name,
                destination_peg,
                destination_level,
            )
        )

        endpoints.append(
            {
                "move": move_index,
                "phase": "GRASP",
                "disk": disk_name,
                "peg": source_peg,
                "level": source_level,
                "position": grasp_position,
            }
        )

        endpoints.append(
            {
                "move": move_index,
                "phase": "PLACE",
                "disk": disk_name,
                "peg": destination_peg,
                "level": destination_level,
                "position": place_position,
            }
        )

        source_stack.pop()

        destination_stack.append(
            disk_name
        )

    return endpoints


# =========================================================
# Search class
# =========================================================

class ManipulationOrientationSearch:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "manipulation_orientation_search"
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
                "manipulation_orientation_search_moveit_py"
            ),
            config_dict=moveit_config,
        )

        self.robot_model = (
            self.robot.get_robot_model()
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        self.logger.info(
            "Manipulation orientation search initialized."
        )

    # =====================================================
    # Static collision environment
    # =====================================================

    def load_static_environment(self):
        """
        Load only:

            table
            peg_1
            peg_2
            peg_3

        Disks are intentionally excluded.

        This diagnostic tests whether the bare robot can
        realize each task endpoint without collision with
        the static Hanoi structure.

        Attached-disk collision validation belongs to the
        later full manipulation planner.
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
            "Static Hanoi environment loaded."
        )

    # =====================================================
    # Initial seed RobotState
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

    def test_endpoint(
        self,
        seed_state,
        rotation,
        endpoint,
    ):
        """
        Test one full 6-DoF tool pose.

        Returns:

            ik_count
            collision_free_count
        """

        target_transform = make_transform(
            rotation,
            endpoint["position"],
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
    # Main search
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "MANIPULATION ORIENTATION SEARCH"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Goal:"
        )

        self.logger.info(
            "Find one fixed tool orientation that is "
            "valid at every GRASP and PLACE endpoint "
            "of the complete 3-disk Hanoi solution."
        )

        self.load_static_environment()

        seed_state = self.get_seed_state()

        endpoints = (
            generate_hanoi_endpoints()
        )

        rotations = (
            generate_canonical_rotations()
        )

        self.logger.info(
            f"Generated {len(rotations)} "
            "canonical orientations."
        )

        self.logger.info(
            f"Generated {len(endpoints)} "
            "task endpoints."
        )

        self.logger.info("")
        self.logger.info(
            "Task endpoints:"
        )

        for endpoint in endpoints:

            position = endpoint[
                "position"
            ]

            self.logger.info(
                f"Move {endpoint['move']} "
                f"{endpoint['phase']}: "
                f"{endpoint['disk']} "
                f"at {endpoint['peg']} "
                f"level {endpoint['level']} -> "
                f"("
                f"{position[0]:.3f}, "
                f"{position[1]:.3f}, "
                f"{position[2]:.3f}"
                f")"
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
                f"ORIENTATION #{orientation_index}"
            )

            self.logger.info(
                "RPY deg = "
                f"("
                f"{rpy_degrees[0]:.0f}, "
                f"{rpy_degrees[1]:.0f}, "
                f"{rpy_degrees[2]:.0f}"
                f")"
            )

            valid_endpoint_count = 0
            total_ik = 0
            total_collision_free = 0

            endpoint_results = []

            for endpoint in endpoints:

                (
                    ik_count,
                    collision_free_count,
                ) = self.test_endpoint(
                    seed_state,
                    rotation,
                    endpoint,
                )

                total_ik += ik_count

                total_collision_free += (
                    collision_free_count
                )

                endpoint_valid = (
                    collision_free_count > 0
                )

                if endpoint_valid:

                    valid_endpoint_count += 1

                endpoint_results.append(
                    {
                        "endpoint": endpoint,
                        "ik": ik_count,
                        "free": (
                            collision_free_count
                        ),
                        "valid": endpoint_valid,
                    }
                )

                status = (
                    "VALID"
                    if endpoint_valid
                    else "INVALID"
                )

                self.logger.info(
                    f"Move {endpoint['move']} "
                    f"{endpoint['phase']} "
                    f"{endpoint['disk']} "
                    f"{endpoint['peg']} "
                    f"L{endpoint['level']}: "
                    f"{status} "
                    f"(IK={ik_count}, "
                    f"free={collision_free_count})"
                )

            fully_valid = (
                valid_endpoint_count
                == len(endpoints)
            )

            results.append(
                {
                    "index": orientation_index,
                    "rotation": rotation,
                    "rpy_degrees": rpy_degrees,
                    "valid_endpoints": (
                        valid_endpoint_count
                    ),
                    "total_ik": total_ik,
                    "total_free": (
                        total_collision_free
                    ),
                    "fully_valid": (
                        fully_valid
                    ),
                    "endpoint_results": (
                        endpoint_results
                    ),
                }
            )

            if fully_valid:

                self.logger.info(
                    "RESULT: FULLY VALID "
                    "FOR ALL TASK ENDPOINTS"
                )

            else:

                self.logger.info(
                    "RESULT: "
                    f"{valid_endpoint_count}/"
                    f"{len(endpoints)} "
                    "endpoints valid"
                )

        # =================================================
        # Ranking
        # =================================================

        results.sort(
            key=lambda result: (
                result["fully_valid"],
                result["valid_endpoints"],
                result["total_free"],
                result["total_ik"],
            ),
            reverse=True,
        )

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "ORIENTATION SEARCH SUMMARY"
        )

        self.logger.info(
            "======================================"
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
                f"  Valid endpoints: "
                f"{result['valid_endpoints']}/"
                f"{len(endpoints)}"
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

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        if fully_valid_results:

            best = (
                fully_valid_results[0]
            )

            rpy = best[
                "rpy_degrees"
            ]

            self.logger.info(
                "BEST COMMON MANIPULATION "
                "ORIENTATION:"
            )

            self.logger.info(
                f"Canonical orientation "
                f"#{best['index']}"
            )

            self.logger.info(
                "RPY degrees:"
            )

            self.logger.info(
                f"  roll  = {rpy[0]:.0f}"
            )

            self.logger.info(
                f"  pitch = {rpy[1]:.0f}"
            )

            self.logger.info(
                f"  yaw   = {rpy[2]:.0f}"
            )

            self.logger.info(
                "This orientation produced at least "
                "one collision-free IK solution at "
                "every grasp/place endpoint."
            )

        else:

            self.logger.warning(
                "NO canonical orientation was valid "
                "at every endpoint."
            )

            self.logger.warning(
                "Do not select an orientation yet."
            )

            self.logger.warning(
                "The next step would be a wider "
                "non-canonical orientation search."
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
        ManipulationOrientationSearch()
    )

    search.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
