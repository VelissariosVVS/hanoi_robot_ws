import math
import os

import numpy as np
import rclpy

from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState

from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import (
    get_package_share_directory,
)

from hanoi_manipulation.scene_geometry import (
    create_initial_environment,
)

from hanoi_manipulation.task_geometry import (
    get_initial_disk_transforms,
    compose,
    translation_matrix,
    rotation_x,
    rotation_y,
    rotation_z,
)

from hanoi_manipulation.pose_utils import (
    transform_to_pose,
)


# =========================================================
# Configuration
# =========================================================

PLANNING_GROUP = "arm"
TIP_LINK = "tool0"

DISK_NAME = "disk_3"

SIDE_CLEARANCE = 0.010
PREGRASP_DISTANCE = 0.050

IK_ATTEMPTS_PER_POSE = 25


# =========================================================
# Helpers
# =========================================================

def rotation_from_rpy(
    roll,
    pitch,
    yaw,
):

    return compose(
        rotation_z(yaw),
        rotation_y(pitch),
        rotation_x(roll),
    )


def rotation_key(
    R,
):

    return tuple(
        np.round(
            R[:3, :3],
            decimals=6,
        ).flatten()
    )


def generate_canonical_orientations():

    angles = [
        0.0,
        math.pi / 2.0,
        math.pi,
        -math.pi / 2.0,
    ]

    unique = {}

    for roll in angles:

        for pitch in angles:

            for yaw in angles:

                R = rotation_from_rpy(
                    roll,
                    pitch,
                    yaw,
                )

                key = rotation_key(
                    R
                )

                if key not in unique:

                    unique[key] = (
                        roll,
                        pitch,
                        yaw,
                        R,
                    )

    return list(
        unique.values()
    )


def radians_to_degrees(
    value,
):

    return round(
        math.degrees(value)
    )


# =========================================================
# Main search class
# =========================================================

class DualPointOrientationSearch:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "dual_point_orientation_search"
        )

        # =================================================
        # MoveIt config
        # =================================================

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

        # =================================================
        # MoveItPy
        # =================================================

        self.robot = MoveItPy(
            node_name=(
                "dual_point_orientation_search_moveit_py"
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
            "Dual-point orientation search initialized."
        )

    # =====================================================
    # Planning scene
    # =====================================================

    def load_environment(self):

        collision_objects = (
            create_initial_environment()
        )

        with (
            self.planning_scene_monitor.read_write()
            as scene
        ):

            scene.remove_all_collision_objects()

            for collision_object in collision_objects:

                scene.apply_collision_object(
                    collision_object
                )

            scene.current_state.update()

        self.logger.info(
            "Hanoi collision environment loaded."
        )

    # =====================================================
    # Build pregrasp and grasp transforms
    # =====================================================

    def build_target_transforms(
        self,
        rotation,
    ):

        disk_transforms = (
            get_initial_disk_transforms()
        )

        T_base_disk = (
            disk_transforms[
                DISK_NAME
            ]
        )

        disk_radius = 0.040

        T_disk_pregrasp_translation = (
            translation_matrix(
                -(
                    disk_radius
                    + SIDE_CLEARANCE
                    + PREGRASP_DISTANCE
                ),
                0.0,
                0.0,
            )
        )

        T_disk_grasp_translation = (
            translation_matrix(
                -(
                    disk_radius
                    + SIDE_CLEARANCE
                ),
                0.0,
                0.0,
            )
        )

        T_disk_pregrasp = compose(
            T_disk_pregrasp_translation,
            rotation,
        )

        T_disk_grasp = compose(
            T_disk_grasp_translation,
            rotation,
        )

        T_base_pregrasp = compose(
            T_base_disk,
            T_disk_pregrasp,
        )

        T_base_grasp = compose(
            T_base_disk,
            T_disk_grasp,
        )

        return (
            T_base_pregrasp,
            T_base_grasp,
        )

    # =====================================================
    # Test one pose
    # =====================================================

    def test_pose(
        self,
        pose,
    ):

        ik_solutions = 0
        collision_free_solutions = 0

        for attempt in range(
            IK_ATTEMPTS_PER_POSE
        ):

            with (
                self.planning_scene_monitor.read_only()
                as scene
            ):

                state = RobotState(
                    self.robot_model
                )

                if attempt == 0:

                    current_positions = (
                        scene.current_state
                        .get_joint_group_positions(
                            PLANNING_GROUP
                        )
                    )

                    state.set_joint_group_positions(
                        PLANNING_GROUP,
                        current_positions,
                    )

                else:

                    state.set_to_random_positions()

                state.update()

                success = (
                    state.set_from_ik(
                        PLANNING_GROUP,
                        pose,
                        TIP_LINK,
                    )
                )

                if not success:

                    continue

                ik_solutions += 1

                state.update()

                in_collision = (
                    scene.is_state_colliding(
                        robot_state=state,
                        joint_model_group_name=(
                            PLANNING_GROUP
                        ),
                        verbose=False,
                    )
                )

                if not in_collision:

                    collision_free_solutions += 1

        return (
            ik_solutions,
            collision_free_solutions,
        )

    # =====================================================
    # Run
    # =====================================================

    def run(self):

        self.load_environment()

        orientations = (
            generate_canonical_orientations()
        )

        self.logger.info(
            f"Unique canonical orientations: "
            f"{len(orientations)}"
        )

        results = []

        for index, (
            roll,
            pitch,
            yaw,
            rotation,
        ) in enumerate(
            orientations,
            start=1,
        ):

            (
                T_base_pregrasp,
                T_base_grasp,
            ) = self.build_target_transforms(
                rotation
            )

            pregrasp_pose = transform_to_pose(
                T_base_pregrasp
            )

            grasp_pose = transform_to_pose(
                T_base_grasp
            )

            (
                pre_ik,
                pre_free,
            ) = self.test_pose(
                pregrasp_pose
            )

            (
                grasp_ik,
                grasp_free,
            ) = self.test_pose(
                grasp_pose
            )

            roll_deg = (
                radians_to_degrees(
                    roll
                )
            )

            pitch_deg = (
                radians_to_degrees(
                    pitch
                )
            )

            yaw_deg = (
                radians_to_degrees(
                    yaw
                )
            )

            self.logger.info(
                "--------------------------------------"
            )

            self.logger.info(
                f"Orientation #{index}"
            )

            self.logger.info(
                f"RPY = "
                f"({roll_deg}, "
                f"{pitch_deg}, "
                f"{yaw_deg}) deg"
            )

            self.logger.info(
                f"PREGRASP: "
                f"IK {pre_ik}/{IK_ATTEMPTS_PER_POSE}, "
                f"collision-free "
                f"{pre_free}/{IK_ATTEMPTS_PER_POSE}"
            )

            self.logger.info(
                f"GRASP: "
                f"IK {grasp_ik}/{IK_ATTEMPTS_PER_POSE}, "
                f"collision-free "
                f"{grasp_free}/{IK_ATTEMPTS_PER_POSE}"
            )

            if (
                pre_free > 0
                and grasp_free > 0
            ):

                score = (
                    pre_free
                    + grasp_free
                )

                results.append(
                    {
                        "index": index,
                        "roll": roll_deg,
                        "pitch": pitch_deg,
                        "yaw": yaw_deg,
                        "pre_ik": pre_ik,
                        "pre_free": pre_free,
                        "grasp_ik": grasp_ik,
                        "grasp_free": grasp_free,
                        "score": score,
                        "rotation": rotation,
                    }
                )

        # =================================================
        # Summary
        # =================================================

        results.sort(
            key=lambda item: (
                item["score"],
                item["grasp_free"],
                item["pre_free"],
            ),
            reverse=True,
        )

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "DUAL-POINT FEASIBLE ORIENTATIONS"
        )

        self.logger.info(
            "======================================"
        )

        if not results:

            self.logger.error(
                "No canonical orientation was "
                "collision-free at BOTH pregrasp "
                "and grasp."
            )

            return

        for rank, result in enumerate(
            results,
            start=1,
        ):

            self.logger.info(
                f"Rank #{rank}"
            )

            self.logger.info(
                f"  original orientation #: "
                f"{result['index']}"
            )

            self.logger.info(
                f"  RPY = "
                f"({result['roll']}, "
                f"{result['pitch']}, "
                f"{result['yaw']}) deg"
            )

            self.logger.info(
                f"  PREGRASP: "
                f"IK={result['pre_ik']}, "
                f"collision-free="
                f"{result['pre_free']}"
            )

            self.logger.info(
                f"  GRASP: "
                f"IK={result['grasp_ik']}, "
                f"collision-free="
                f"{result['grasp_free']}"
            )

            self.logger.info(
                f"  combined score = "
                f"{result['score']}"
            )

            self.logger.info(
                "  rotation matrix:"
            )

            matrix = (
                result["rotation"][
                    :3,
                    :3,
                ]
            )

            for row in matrix:

                self.logger.info(
                    "    "
                    + " ".join(
                        f"{value: .4f}"
                        for value in row
                    )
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
        DualPointOrientationSearch()
    )

    search.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
