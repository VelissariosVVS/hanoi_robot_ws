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

IK_ATTEMPTS_PER_POINT = 10


# =========================================================
# Scan configuration
# =========================================================
#
# We are investigating the problematic physical pose:
#
#   disk_3 at stack level L0
#
# Current nominal side-grasp target:
#
#   x = 0.200
#   z = -0.015
#
# We keep orientation fixed and scan x/z around this pose.
# =========================================================

PEG_Y = {
    "p1": -0.150,
    "p3": 0.150,
}

PEGS_TO_SCAN = [
    "p1",
    "p3",
]


# x:
#
# 0.140, 0.145, ..., 0.210
#
X_VALUES = [
    0.140 + 0.005 * index
    for index in range(15)
]


# z:
#
# -0.015, -0.010, ..., 0.080
#
Z_VALUES = [
    -0.015 + 0.005 * index
    for index in range(20)
]


# Fixed orientation used by the previous tests.
#
# RPY:
#
#   roll  = 180 deg
#   pitch =   0 deg
#   yaw   =   0 deg
#
ROLL_DEG = 180.0
PITCH_DEG = 0.0
YAW_DEG = 0.0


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
    RPY convention:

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
# Workspace scan
# =========================================================

class Disk3LowWorkspaceScan:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "disk3_low_workspace_scan"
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
                "disk3_low_workspace_scan_moveit_py"
            ),
            config_dict=moveit_config,
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        roll = math.radians(
            ROLL_DEG
        )

        pitch = math.radians(
            PITCH_DEG
        )

        yaw = math.radians(
            YAW_DEG
        )

        self.rotation = rpy_to_rotation(
            roll,
            pitch,
            yaw,
        )

        self.logger.info(
            "Disk-3 low workspace scan initialized."
        )

    # =====================================================
    # Static Hanoi scene
    # =====================================================

    def load_static_environment(self):
        """
        Load only:

            table
            peg_1
            peg_2
            peg_3

        The disks are removed.

        This isolates robot reachability and collision
        feasibility near the low disk-3 contact region.
        """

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
    # Test one Cartesian target
    # =====================================================

    def test_point(
        self,
        seed_state,
        x,
        y,
        z,
    ):
        """
        Test one fixed full-pose target.

        Returns:

            ik_count
            collision_free_count
        """

        target_transform = make_transform(
            self.rotation,
            [
                x,
                y,
                z,
            ],
        )

        target_pose = transform_to_pose(
            target_transform
        )

        ik_count = 0
        collision_free_count = 0

        for attempt in range(
            IK_ATTEMPTS_PER_POINT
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
    # Scan one peg
    # =====================================================

    def scan_peg(
        self,
        peg_name,
        seed_state,
    ):

        peg_y = PEG_Y[
            peg_name
        ]

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"WORKSPACE SCAN FOR {peg_name}"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"Fixed y = {peg_y:.3f}"
        )

        self.logger.info(
            "Fixed orientation RPY = "
            f"("
            f"{ROLL_DEG:.0f}, "
            f"{PITCH_DEG:.0f}, "
            f"{YAW_DEG:.0f}"
            f") deg"
        )

        results = []

        total_points = (
            len(X_VALUES)
            * len(Z_VALUES)
        )

        point_index = 0

        for x in X_VALUES:

            for z in Z_VALUES:

                point_index += 1

                (
                    ik_count,
                    free_count,
                ) = self.test_point(
                    seed_state,
                    x,
                    peg_y,
                    z,
                )

                result = {
                    "x": x,
                    "y": peg_y,
                    "z": z,
                    "ik": ik_count,
                    "free": free_count,
                    "ik_reachable": (
                        ik_count > 0
                    ),
                    "collision_free": (
                        free_count > 0
                    ),
                }

                results.append(
                    result
                )

                if (
                    point_index % 25 == 0
                    or point_index
                    == total_points
                ):

                    self.logger.info(
                        f"{peg_name}: "
                        f"progress "
                        f"{point_index}/"
                        f"{total_points}"
                    )

        return results

    # =====================================================
    # Summarize one peg
    # =====================================================

    def summarize_peg(
        self,
        peg_name,
        results,
    ):

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"RESULTS FOR {peg_name}"
        )

        self.logger.info(
            "======================================"
        )

        ik_reachable_points = [
            result
            for result in results
            if result[
                "ik_reachable"
            ]
        ]

        collision_free_points = [
            result
            for result in results
            if result[
                "collision_free"
            ]
        ]

        self.logger.info(
            f"Total scanned points: "
            f"{len(results)}"
        )

        self.logger.info(
            f"IK-reachable points: "
            f"{len(ik_reachable_points)}"
        )

        self.logger.info(
            f"Collision-free points: "
            f"{len(collision_free_points)}"
        )

        # =================================================
        # Nominal target
        # =================================================

        nominal_result = None

        for result in results:

            if (
                abs(
                    result["x"]
                    - 0.200
                )
                < 1e-9
                and
                abs(
                    result["z"]
                    - (-0.015)
                )
                < 1e-9
            ):

                nominal_result = result

                break

        if nominal_result is not None:

            self.logger.info("")
            self.logger.info(
                "CURRENT NOMINAL DISK_3 L0 TARGET:"
            )

            self.logger.info(
                f"  x = "
                f"{nominal_result['x']:.3f}"
            )

            self.logger.info(
                f"  z = "
                f"{nominal_result['z']:.3f}"
            )

            self.logger.info(
                f"  IK = "
                f"{nominal_result['ik']}"
            )

            self.logger.info(
                f"  collision-free = "
                f"{nominal_result['free']}"
            )

        # =================================================
        # Lowest reachable Z for each X
        # =================================================

        self.logger.info("")
        self.logger.info(
            "LOWEST IK-REACHABLE Z FOR EACH X:"
        )

        for x in X_VALUES:

            points_for_x = [
                result
                for result in results
                if (
                    abs(
                        result["x"]
                        - x
                    )
                    < 1e-9
                    and
                    result[
                        "ik_reachable"
                    ]
                )
            ]

            if points_for_x:

                lowest = min(
                    points_for_x,
                    key=lambda result: (
                        result["z"]
                    ),
                )

                self.logger.info(
                    f"  x={x:.3f} -> "
                    f"z_min={lowest['z']:.3f} "
                    f"(IK={lowest['ik']}, "
                    f"free={lowest['free']})"
                )

            else:

                self.logger.info(
                    f"  x={x:.3f} -> "
                    f"NO IK in scanned z range"
                )

        # =================================================
        # Lowest collision-free Z for each X
        # =================================================

        self.logger.info("")
        self.logger.info(
            "LOWEST COLLISION-FREE Z FOR EACH X:"
        )

        for x in X_VALUES:

            points_for_x = [
                result
                for result in results
                if (
                    abs(
                        result["x"]
                        - x
                    )
                    < 1e-9
                    and
                    result[
                        "collision_free"
                    ]
                )
            ]

            if points_for_x:

                lowest = min(
                    points_for_x,
                    key=lambda result: (
                        result["z"]
                    ),
                )

                self.logger.info(
                    f"  x={x:.3f} -> "
                    f"z_min={lowest['z']:.3f} "
                    f"(IK={lowest['ik']}, "
                    f"free={lowest['free']})"
                )

            else:

                self.logger.info(
                    f"  x={x:.3f} -> "
                    f"NO collision-free IK"
                )

        # =================================================
        # Points nearest nominal target
        # =================================================

        collision_free_sorted = sorted(
            collision_free_points,
            key=lambda result: (
                (
                    result["x"]
                    - 0.200
                ) ** 2
                +
                (
                    result["z"]
                    - (-0.015)
                ) ** 2
            ),
        )

        self.logger.info("")
        self.logger.info(
            "10 COLLISION-FREE POINTS "
            "NEAREST THE CURRENT TARGET:"
        )

        for rank, result in enumerate(
            collision_free_sorted[:10],
            start=1,
        ):

            dx = (
                result["x"]
                - 0.200
            )

            dz = (
                result["z"]
                - (-0.015)
            )

            distance = math.sqrt(
                dx ** 2
                + dz ** 2
            )

            self.logger.info(
                f"  #{rank}: "
                f"x={result['x']:.3f}, "
                f"z={result['z']:.3f}, "
                f"distance="
                f"{distance:.4f} m, "
                f"IK={result['ik']}, "
                f"free={result['free']}"
            )

    # =====================================================
    # Run
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "DISK_3 LOW-LEVEL WORKSPACE SCAN"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Purpose:"
        )

        self.logger.info(
            "Determine whether the disk_3 L0 "
            "failure is caused primarily by "
            "Cartesian translation rather than "
            "tool orientation."
        )

        self.logger.info(
            f"x range: "
            f"{X_VALUES[0]:.3f} -> "
            f"{X_VALUES[-1]:.3f}"
        )

        self.logger.info(
            f"z range: "
            f"{Z_VALUES[0]:.3f} -> "
            f"{Z_VALUES[-1]:.3f}"
        )

        self.logger.info(
            "step = 0.005 m"
        )

        self.load_static_environment()

        seed_state = (
            self.get_seed_state()
        )

        all_results = {}

        for peg_name in (
            PEGS_TO_SCAN
        ):

            results = self.scan_peg(
                peg_name,
                seed_state,
            )

            all_results[
                peg_name
            ] = results

        self.logger.info("")
        self.logger.info(
            "######################################"
        )

        self.logger.info(
            "FINAL WORKSPACE SCAN SUMMARY"
        )

        self.logger.info(
            "######################################"
        )

        for peg_name in (
            PEGS_TO_SCAN
        ):

            self.summarize_peg(
                peg_name,
                all_results[
                    peg_name
                ],
            )

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Workspace scan completed."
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

    scan = (
        Disk3LowWorkspaceScan()
    )

    scan.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()

