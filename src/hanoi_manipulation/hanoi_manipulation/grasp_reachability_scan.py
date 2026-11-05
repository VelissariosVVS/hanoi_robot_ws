import math
import os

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

Y_TARGET = -0.150
Z_TARGET = 0.025

X_START = 0.150
X_END = 0.200
X_STEP = 0.005

IK_ATTEMPTS_PER_POINT = 25


# =========================================================
# Fixed orientation
# =========================================================

def get_test_rotation():

    roll = 0.0
    pitch = math.pi
    yaw = math.pi

    return compose(
        rotation_z(yaw),
        rotation_y(pitch),
        rotation_x(roll),
    )


# =========================================================
# Reachability scan
# =========================================================

class GraspReachabilityScan:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "grasp_reachability_scan"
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
                "grasp_reachability_scan_moveit_py"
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
            "Grasp reachability scan initialized."
        )

    # =====================================================
    # Environment
    # =====================================================

    def load_environment(self):

        objects = (
            create_initial_environment()
        )

        with (
            self.planning_scene_monitor.read_write()
            as scene
        ):

            scene.remove_all_collision_objects()

            for collision_object in objects:

                scene.apply_collision_object(
                    collision_object
                )

            scene.current_state.update()

        self.logger.info(
            "Hanoi collision environment loaded."
        )

    # =====================================================
    # Test one Cartesian point
    # =====================================================

    def test_point(
        self,
        x,
    ):

        rotation = (
            get_test_rotation()
        )

        T_translation = (
            translation_matrix(
                x,
                Y_TARGET,
                Z_TARGET,
            )
        )

        T_target = compose(
            T_translation,
            rotation,
        )

        pose = transform_to_pose(
            T_target
        )

        ik_solutions = 0
        collision_free = 0

        for attempt in range(
            IK_ATTEMPTS_PER_POINT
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

                ik_success = (
                    state.set_from_ik(
                        PLANNING_GROUP,
                        pose,
                        TIP_LINK,
                    )
                )

                if not ik_success:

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

                    collision_free += 1

        return (
            ik_solutions,
            collision_free,
        )

    # =====================================================
    # Run scan
    # =====================================================

    def run(self):

        self.load_environment()

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "GRASP REACHABILITY SCAN"
        )

        self.logger.info(
            "Fixed RPY = (0, 180, 180) deg"
        )

        self.logger.info(
            f"Fixed y = {Y_TARGET:.3f}"
        )

        self.logger.info(
            f"Fixed z = {Z_TARGET:.3f}"
        )

        self.logger.info(
            "======================================"
        )

        x = X_START

        results = []

        while x <= X_END + 1e-9:

            (
                ik_solutions,
                collision_free,
            ) = self.test_point(
                x
            )

            results.append(
                (
                    x,
                    ik_solutions,
                    collision_free,
                )
            )

            self.logger.info(
                f"x={x:.3f} -> "
                f"IK "
                f"{ik_solutions}/"
                f"{IK_ATTEMPTS_PER_POINT}, "
                f"collision-free "
                f"{collision_free}/"
                f"{IK_ATTEMPTS_PER_POINT}"
            )

            x += X_STEP

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "REACHABILITY SUMMARY"
        )

        self.logger.info(
            "======================================"
        )

        last_reachable = None

        for (
            x,
            ik_solutions,
            collision_free,
        ) in results:

            status = (
                "REACHABLE"
                if ik_solutions > 0
                else "UNREACHABLE"
            )

            self.logger.info(
                f"x={x:.3f}: "
                f"{status} "
                f"(IK={ik_solutions}, "
                f"free={collision_free})"
            )

            if ik_solutions > 0:

                last_reachable = x

        if last_reachable is None:

            self.logger.error(
                "No tested point was reachable."
            )

        else:

            self.logger.info(
                f"Farthest tested reachable x: "
                f"{last_reachable:.3f} m"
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
        GraspReachabilityScan()
    )

    scan.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
