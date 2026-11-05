import math

import numpy as np
import rclpy

from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState

from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import (
    get_package_share_directory,
)

from hanoi_manipulation.task_geometry import (
    get_initial_disk_transforms,
    rotation_x,
    rotation_y,
    rotation_z,
)

from hanoi_manipulation.grasp_geometry import (
    get_pregrasp_pose,
)

from hanoi_manipulation.pose_utils import (
    transform_to_pose,
)


# =========================================================
# Configuration
# =========================================================

PLANNING_GROUP = "arm"
TIP_LINK = "tool0"

IK_ATTEMPTS_PER_ORIENTATION = 25

ANGLE_VALUES = [
    0.0,
    math.pi / 2.0,
    math.pi,
    -math.pi / 2.0,
]


# =========================================================
# Rotation utilities
# =========================================================

def rotation_from_rpy(
    roll,
    pitch,
    yaw,
):
    """
    Construct a homogeneous rotation matrix using:

        R = Rz(yaw) Ry(pitch) Rx(roll)

    This follows the common fixed-axis roll-pitch-yaw
    composition convention.
    """

    return (
        rotation_z(yaw)
        @ rotation_y(pitch)
        @ rotation_x(roll)
    )


def generate_unique_orientations():
    """
    Generate unique orientations obtained from
    roll, pitch, yaw values that are multiples of 90 deg.

    Many RPY combinations represent the same physical
    orientation, so duplicate rotation matrices are removed.
    """

    orientations = []

    for roll in ANGLE_VALUES:
        for pitch in ANGLE_VALUES:
            for yaw in ANGLE_VALUES:

                T_rotation = rotation_from_rpy(
                    roll,
                    pitch,
                    yaw,
                )

                R = T_rotation[:3, :3]

                duplicate = False

                for existing in orientations:
                    if np.allclose(
                        R,
                        existing["R"],
                        atol=1e-8,
                    ):
                        duplicate = True
                        break

                if duplicate:
                    continue

                orientations.append(
                    {
                        "roll": roll,
                        "pitch": pitch,
                        "yaw": yaw,
                        "R": R.copy(),
                    }
                )

    return orientations


def radians_to_degrees(angle):
    return math.degrees(angle)


# =========================================================
# Orientation search
# =========================================================

class OrientationSearch:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "orientation_search"
        )

        # =================================================
        # MoveIt configuration
        # =================================================

        moveit_config_share = (
            get_package_share_directory(
                "hanoi_moveit_config"
            )
        )

        moveit_cpp_config = (
            moveit_config_share
            + "/config/moveit_cpp.yaml"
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

        # =================================================
        # MoveItPy
        # =================================================

        self.robot = MoveItPy(
            node_name="orientation_search_moveit_py",
            config_dict=moveit_config,
        )

        self.robot_model = (
            self.robot.get_robot_model()
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        self.logger.info(
            "Orientation search initialized."
        )

    # =====================================================
    # Search
    # =====================================================

    def run(self):

        self.logger.info(
            "========================================"
        )

        self.logger.info(
            "FULL-POSE ORIENTATION SEARCH"
        )

        self.logger.info(
            "========================================"
        )

        # =================================================
        # Keep the existing disk_3 pregrasp position
        # =================================================

        disk_transforms = (
            get_initial_disk_transforms()
        )

        T_base_disk3 = (
            disk_transforms["disk_3"]
        )

        T_base_pregrasp = (
            get_pregrasp_pose(
                T_base_disk3,
                "disk_3",
            )
        )

        target_position = (
            T_base_pregrasp[:3, 3].copy()
        )

        self.logger.info(
            "Fixed target position:"
        )

        self.logger.info(
            f"x = {target_position[0]:.4f}, "
            f"y = {target_position[1]:.4f}, "
            f"z = {target_position[2]:.4f}"
        )

        # =================================================
        # Generate canonical orientations
        # =================================================

        orientations = (
            generate_unique_orientations()
        )

        self.logger.info(
            f"Unique orientations to test: "
            f"{len(orientations)}"
        )

        successful_orientations = []

        # =================================================
        # Test each orientation
        # =================================================

        for orientation_index, orientation in enumerate(
            orientations,
            start=1,
        ):

            roll = orientation["roll"]
            pitch = orientation["pitch"]
            yaw = orientation["yaw"]

            # ---------------------------------------------
            # Construct full target transform
            # ---------------------------------------------

            T_target = np.eye(
                4,
                dtype=float,
            )

            T_target[:3, :3] = (
                orientation["R"]
            )

            T_target[:3, 3] = (
                target_position
            )

            target_pose = (
                transform_to_pose(
                    T_target
                )
            )

            ik_success_count = 0
            collision_free_count = 0

            # ---------------------------------------------
            # Multiple random IK seeds
            # ---------------------------------------------

            for attempt in range(
                1,
                IK_ATTEMPTS_PER_ORIENTATION + 1,
            ):

                with (
                    self.planning_scene_monitor.read_only()
                    as scene
                ):

                    goal_state = RobotState(
                        self.robot_model
                    )

                    if attempt == 1:

                        current_positions = (
                            scene.current_state
                            .get_joint_group_positions(
                                PLANNING_GROUP
                            )
                        )

                        goal_state.set_joint_group_positions(
                            PLANNING_GROUP,
                            current_positions,
                        )

                    else:

                        goal_state.set_to_random_positions()

                    goal_state.update()

                    ik_success = (
                        goal_state.set_from_ik(
                            PLANNING_GROUP,
                            target_pose,
                            TIP_LINK,
                        )
                    )

                    if not ik_success:
                        continue

                    ik_success_count += 1

                    goal_state.update()

                    in_collision = (
                        scene.is_state_colliding(
                            robot_state=goal_state,
                            joint_model_group_name=(
                                PLANNING_GROUP
                            ),
                            verbose=False,
                        )
                    )

                    if not in_collision:
                        collision_free_count += 1

            # ---------------------------------------------
            # Print result
            # ---------------------------------------------

            roll_deg = radians_to_degrees(
                roll
            )

            pitch_deg = radians_to_degrees(
                pitch
            )

            yaw_deg = radians_to_degrees(
                yaw
            )

            self.logger.info(
                f"[{orientation_index:02d}/"
                f"{len(orientations):02d}] "
                f"RPY = "
                f"({roll_deg:6.1f}, "
                f"{pitch_deg:6.1f}, "
                f"{yaw_deg:6.1f}) deg"
            )

            self.logger.info(
                f"    IK solutions: "
                f"{ik_success_count}/"
                f"{IK_ATTEMPTS_PER_ORIENTATION}"
            )

            self.logger.info(
                f"    Collision-free: "
                f"{collision_free_count}/"
                f"{IK_ATTEMPTS_PER_ORIENTATION}"
            )

            if collision_free_count > 0:

                successful_orientations.append(
                    {
                        "roll": roll,
                        "pitch": pitch,
                        "yaw": yaw,
                        "ik_success_count": (
                            ik_success_count
                        ),
                        "collision_free_count": (
                            collision_free_count
                        ),
                        "R": orientation["R"],
                    }
                )

        # =================================================
        # Summary
        # =================================================

        self.logger.info(
            "========================================"
        )

        self.logger.info(
            "ORIENTATION SEARCH SUMMARY"
        )

        self.logger.info(
            "========================================"
        )

        if not successful_orientations:

            self.logger.error(
                "No collision-free canonical "
                "orientation was found."
            )

            self.logger.error(
                "The next step would be a finer "
                "orientation search."
            )

            return False

        # Sort by number of collision-free solutions.
        successful_orientations.sort(
            key=lambda item: (
                item["collision_free_count"]
            ),
            reverse=True,
        )

        self.logger.info(
            f"Feasible orientations found: "
            f"{len(successful_orientations)}"
        )

        self.logger.info(
            "Best orientations:"
        )

        for rank, result in enumerate(
            successful_orientations,
            start=1,
        ):

            roll_deg = radians_to_degrees(
                result["roll"]
            )

            pitch_deg = radians_to_degrees(
                result["pitch"]
            )

            yaw_deg = radians_to_degrees(
                result["yaw"]
            )

            self.logger.info(
                f"#{rank}: "
                f"RPY = "
                f"({roll_deg:.1f}, "
                f"{pitch_deg:.1f}, "
                f"{yaw_deg:.1f}) deg, "
                f"IK = "
                f"{result['ik_success_count']}, "
                f"collision-free = "
                f"{result['collision_free_count']}"
            )

            self.logger.info(
                "Rotation matrix:"
            )

            self.logger.info(
                "\n"
                + np.array2string(
                    result["R"],
                    precision=4,
                    suppress_small=True,
                )
            )

        return True


# =========================================================
# Main
# =========================================================

def main(args=None):

    rclpy.init(
        args=args
    )

    search = OrientationSearch()

    search.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
