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
    inverse_transform,
    translation_matrix,
    get_initial_disk_transforms,
)

from hanoi_manipulation.grasp_geometry import (
    get_pregrasp_pose,
    get_grasp_pose,
)

from hanoi_manipulation.pose_utils import (
    transform_to_pose,
)


# =========================================================
# Configuration
# =========================================================

PLANNING_GROUP = "arm"

# Current semantic TCP is still coincident with joint7.
TIP_LINK = "tool0"

DISK_NAME = "disk_3"

TCP_OFFSET = 0.050

IK_ATTEMPTS_PER_TARGET = 25


# =========================================================
# Candidate local TCP offsets
# =========================================================

TCP_OFFSETS = {
    "+X": translation_matrix(
        TCP_OFFSET,
        0.0,
        0.0,
    ),
    "-X": translation_matrix(
        -TCP_OFFSET,
        0.0,
        0.0,
    ),
    "+Y": translation_matrix(
        0.0,
        TCP_OFFSET,
        0.0,
    ),
    "-Y": translation_matrix(
        0.0,
        -TCP_OFFSET,
        0.0,
    ),
    "+Z": translation_matrix(
        0.0,
        0.0,
        TCP_OFFSET,
    ),
    "-Z": translation_matrix(
        0.0,
        0.0,
        -TCP_OFFSET,
    ),
}


# =========================================================
# Search class
# =========================================================

class TcpOffsetAxisSearch:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "tcp_offset_axis_search"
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
                "tcp_offset_axis_search_moveit_py"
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
            "TCP offset axis search initialized."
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
    # Test one pose
    # =====================================================

    def test_pose(
        self,
        target_transform,
    ):

        pose = transform_to_pose(
            target_transform
        )

        ik_solutions = 0
        collision_free = 0

        for attempt in range(
            IK_ATTEMPTS_PER_TARGET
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
    # Run
    # =====================================================

    def run(self):

        self.load_environment()

        disk_transforms = (
            get_initial_disk_transforms()
        )

        T_base_disk = (
            disk_transforms[
                DISK_NAME
            ]
        )

        # These are the desired poses of the FUTURE TCP.
        T_base_tcp_pregrasp = (
            get_pregrasp_pose(
                T_base_disk,
                DISK_NAME,
            )
        )

        T_base_tcp_grasp = (
            get_grasp_pose(
                T_base_disk,
                DISK_NAME,
            )
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "TCP OFFSET AXIS SEARCH"
        )

        self.logger.info(
            f"Candidate offset length: "
            f"{TCP_OFFSET:.3f} m"
        )

        self.logger.info(
            "Current tool0 remains unchanged."
        )

        self.logger.info(
            "No URDF modification is being tested."
        )

        self.logger.info(
            "======================================"
        )

        results = []

        for (
            axis_name,
            T_joint7_tcp,
        ) in TCP_OFFSETS.items():

            # =============================================
            # We currently solve IK for joint7/tool0,
            # because they are coincident.
            #
            # Desired:
            #
            #   T_base_tcp
            #       =
            #   T_base_joint7 * T_joint7_tcp
            #
            # Therefore:
            #
            #   T_base_joint7
            #       =
            #   T_base_tcp * inverse(T_joint7_tcp)
            # =============================================

            T_tcp_joint7 = (
                inverse_transform(
                    T_joint7_tcp
                )
            )

            T_base_joint7_pregrasp = (
                compose(
                    T_base_tcp_pregrasp,
                    T_tcp_joint7,
                )
            )

            T_base_joint7_grasp = (
                compose(
                    T_base_tcp_grasp,
                    T_tcp_joint7,
                )
            )

            (
                pre_ik,
                pre_free,
            ) = self.test_pose(
                T_base_joint7_pregrasp
            )

            (
                grasp_ik,
                grasp_free,
            ) = self.test_pose(
                T_base_joint7_grasp
            )

            feasible = (
                pre_free > 0
                and grasp_free > 0
            )

            score = (
                pre_free
                + grasp_free
            )

            results.append(
                {
                    "axis": axis_name,
                    "pre_ik": pre_ik,
                    "pre_free": pre_free,
                    "grasp_ik": grasp_ik,
                    "grasp_free": grasp_free,
                    "feasible": feasible,
                    "score": score,
                }
            )

            self.logger.info(
                "--------------------------------------"
            )

            self.logger.info(
                f"TCP offset direction: "
                f"{axis_name}"
            )

            self.logger.info(
                f"PREGRASP: "
                f"IK={pre_ik}/"
                f"{IK_ATTEMPTS_PER_TARGET}, "
                f"free={pre_free}/"
                f"{IK_ATTEMPTS_PER_TARGET}"
            )

            self.logger.info(
                f"GRASP: "
                f"IK={grasp_ik}/"
                f"{IK_ATTEMPTS_PER_TARGET}, "
                f"free={grasp_free}/"
                f"{IK_ATTEMPTS_PER_TARGET}"
            )

        # =================================================
        # Ranking
        # =================================================

        results.sort(
            key=lambda item: (
                item["feasible"],
                item["score"],
                item["grasp_free"],
            ),
            reverse=True,
        )

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "TCP OFFSET SEARCH SUMMARY"
        )

        self.logger.info(
            "======================================"
        )

        for rank, result in enumerate(
            results,
            start=1,
        ):

            status = (
                "FEASIBLE"
                if result["feasible"]
                else "NOT FEASIBLE"
            )

            self.logger.info(
                f"Rank #{rank}: "
                f"{result['axis']} "
                f"-> {status}"
            )

            self.logger.info(
                f"  PREGRASP: "
                f"IK={result['pre_ik']}, "
                f"free={result['pre_free']}"
            )

            self.logger.info(
                f"  GRASP: "
                f"IK={result['grasp_ik']}, "
                f"free={result['grasp_free']}"
            )

        feasible_results = [
            result
            for result in results
            if result["feasible"]
        ]

        self.logger.info(
            "======================================"
        )

        if feasible_results:

            best = feasible_results[0]

            self.logger.info(
                "BEST CANDIDATE:"
            )

            self.logger.info(
                f"Local joint7 direction: "
                f"{best['axis']}"
            )

            self.logger.info(
                f"Offset magnitude: "
                f"{TCP_OFFSET:.3f} m"
            )

        else:

            self.logger.error(
                "No 5 cm local-axis TCP offset "
                "made both poses feasible."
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
        TcpOffsetAxisSearch()
    )

    search.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()

