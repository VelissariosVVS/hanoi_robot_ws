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
    DISK_OUTER_RADIUS,
    get_disk_transform,
    translation_matrix,
    rotation_x,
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

IK_ATTEMPTS_PER_POSE = 25


# =========================================================
# Side-suction orientation
# =========================================================
#
# The suction assembly extends along tool local +X.
#
# RPY:
#
#   roll  = 180 deg
#   pitch =   0 deg
#   yaw   =   0 deg
#
# Therefore local +X remains aligned with base +X.
#
# During a side grasp from the robot-facing side of a disk,
# the tool approaches the disk in the +X direction.
# =========================================================

SIDE_SUCTION_ROTATION = rotation_x(
    math.pi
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
# Side-suction grasp transform
# =========================================================

def get_side_suction_pose(
    disk_name,
    peg_name,
    level,
):
    """
    Compute the full SE(3) tool0 contact pose for side suction.

    Disk frame:

        origin = geometric centre of disk.

    Side suction contact:

        x = -outer_radius
        y = 0
        z = 0

    relative to the disk frame.

    This places tool0 on the robot-facing outer surface
    of the disk.

    The suction tool local +X axis points toward the
    disk centre.
    """

    if disk_name not in DISK_OUTER_RADIUS:

        raise ValueError(
            f"Unknown disk: {disk_name}"
        )

    T_base_disk = get_disk_transform(
        disk_name=disk_name,
        peg_name=peg_name,
        level=level,
    )

    T_disk_contact = translation_matrix(
        -DISK_OUTER_RADIUS[
            disk_name
        ],
        0.0,
        0.0,
    )

    return compose(
        T_base_disk,
        T_disk_contact,
        SIDE_SUCTION_ROTATION,
    )


# =========================================================
# Diagnostic
# =========================================================

class SideSuctionEndpointTest:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "side_suction_endpoint_test"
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
                "side_suction_endpoint_test_moveit_py"
            ),
            config_dict=moveit_config,
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        self.logger.info(
            "Side-suction endpoint test initialized."
        )

    # =====================================================
    # Static environment
    # =====================================================

    def load_static_environment(self):
        """
        Load only:

            table
            peg_1
            peg_2
            peg_3

        Disks are deliberately excluded.

        The purpose of this diagnostic is to test the
        robot's full-pose reachability and collision
        feasibility at the intended suction contact pose.

        The manipulated disk itself will later be handled
        through attach/detach semantics.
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
    # Test one endpoint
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
    # Run complete Hanoi endpoint sequence
    # =====================================================

    def run(self):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "SIDE-SUCTION 14-ENDPOINT TEST"
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Orientation: RPY = (180, 0, 0) deg"
        )

        self.logger.info(
            "tool0 is the suction contact point."
        )

        self.load_static_environment()

        seed_state = (
            self.get_seed_state()
        )

        # -------------------------------------------------
        # Logical Hanoi state
        #
        # Lists are stored:
        #
        # bottom -> top
        # -------------------------------------------------

        stacks = {
            "peg_1": [
                "disk_1",
                "disk_2",
                "disk_3",
            ],
            "peg_2": [],
            "peg_3": [],
        }

        results = []

        endpoint_number = 0

        for move_number, (
            disk_name,
            source_peg,
            destination_peg,
        ) in enumerate(
            HANOI_MOVES,
            start=1,
        ):

            # =============================================
            # Validate logical source state
            # =============================================

            if not stacks[source_peg]:

                raise RuntimeError(
                    f"Move {move_number}: "
                    f"{source_peg} is empty."
                )

            if (
                stacks[source_peg][-1]
                != disk_name
            ):

                raise RuntimeError(
                    f"Move {move_number}: "
                    f"{disk_name} is not on top "
                    f"of {source_peg}."
                )

            source_level = (
                len(
                    stacks[source_peg]
                )
                - 1
            )

            destination_level = len(
                stacks[destination_peg]
            )

            # =============================================
            # GRASP endpoint
            # =============================================

            endpoint_number += 1

            grasp_transform = (
                get_side_suction_pose(
                    disk_name=disk_name,
                    peg_name=source_peg,
                    level=source_level,
                )
            )

            grasp_position = (
                grasp_transform[
                    :3,
                    3,
                ]
            )

            (
                grasp_ik,
                grasp_free,
            ) = self.test_pose(
                seed_state,
                grasp_transform,
            )

            grasp_valid = (
                grasp_free > 0
            )

            results.append(
                {
                    "endpoint": endpoint_number,
                    "move": move_number,
                    "phase": "GRASP",
                    "disk": disk_name,
                    "peg": source_peg,
                    "level": source_level,
                    "x": grasp_position[0],
                    "y": grasp_position[1],
                    "z": grasp_position[2],
                    "ik": grasp_ik,
                    "free": grasp_free,
                    "valid": grasp_valid,
                }
            )

            # =============================================
            # PLACE endpoint
            # =============================================

            endpoint_number += 1

            place_transform = (
                get_side_suction_pose(
                    disk_name=disk_name,
                    peg_name=destination_peg,
                    level=destination_level,
                )
            )

            place_position = (
                place_transform[
                    :3,
                    3,
                ]
            )

            (
                place_ik,
                place_free,
            ) = self.test_pose(
                seed_state,
                place_transform,
            )

            place_valid = (
                place_free > 0
            )

            results.append(
                {
                    "endpoint": endpoint_number,
                    "move": move_number,
                    "phase": "PLACE",
                    "disk": disk_name,
                    "peg": destination_peg,
                    "level": destination_level,
                    "x": place_position[0],
                    "y": place_position[1],
                    "z": place_position[2],
                    "ik": place_ik,
                    "free": place_free,
                    "valid": place_valid,
                }
            )

            # =============================================
            # Apply logical Hanoi move
            # =============================================

            stacks[source_peg].pop()

            stacks[destination_peg].append(
                disk_name
            )

        # =================================================
        # Summary
        # =================================================

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "SIDE-SUCTION ENDPOINT SUMMARY"
        )

        self.logger.info(
            "======================================"
        )

        valid_count = 0

        for result in results:

            if result["valid"]:

                valid_count += 1

                status = "VALID"

            else:

                status = "INVALID"

            self.logger.info(
                f"Endpoint "
                f"{result['endpoint']:02d}/14 | "
                f"Move {result['move']} | "
                f"{result['phase']} | "
                f"{result['disk']} | "
                f"{result['peg']} "
                f"L{result['level']} | "
                f"x={result['x']:.3f}, "
                f"y={result['y']:.3f}, "
                f"z={result['z']:.3f} | "
                f"{status} "
                f"(IK={result['ik']}, "
                f"free={result['free']})"
            )

        self.logger.info("")
        self.logger.info(
            "--------------------------------------"
        )

        self.logger.info(
            f"VALID ENDPOINTS: "
            f"{valid_count}/14"
        )

        self.logger.info(
            "--------------------------------------"
        )

        invalid_results = [
            result
            for result in results
            if not result["valid"]
        ]

        if not invalid_results:

            self.logger.info(
                "ALL 14 SIDE-SUCTION ENDPOINTS "
                "ARE REACHABLE AND "
                "COLLISION-FREE."
            )

            self.logger.info(
                "Endpoint feasibility PASSED."
            )

        else:

            self.logger.warning(
                f"{len(invalid_results)} "
                "endpoint(s) remain invalid."
            )

            for result in invalid_results:

                self.logger.warning(
                    f"FAILED: "
                    f"Move {result['move']} "
                    f"{result['phase']} "
                    f"{result['disk']} "
                    f"{result['peg']} "
                    f"L{result['level']} "
                    f"(IK={result['ik']}, "
                    f"free={result['free']})"
                )

        self.logger.info("")
        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "Endpoint test completed."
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

    test = (
        SideSuctionEndpointTest()
    )

    test.run()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
