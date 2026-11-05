import os
import time

import rclpy

from rclpy.node import Node

from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
)

from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState

from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import (
    get_package_share_directory,
)

from hanoi_manipulation.hanoi_solver import (
    NUM_DISKS,
    PEG_POSITIONS,
    disk_center_z,
    solve_hanoi,
)

from hanoi_manipulation.scene_geometry import (
    create_initial_environment,
)


# =========================================================
# Robot / MoveIt
# =========================================================

PLANNING_GROUP = "arm"
TIP_LINK = "joint7"


# =========================================================
# Hanoi geometry
# =========================================================

DISK_RADII = {
    "disk_1": 0.060,
    "disk_2": 0.050,
    "disk_3": 0.040,
}

SAFE_Z = 0.250

SIDE_GAP = 0.010

PREGRASP_DISTANCE = 0.050


# =========================================================
# Search parameters
# =========================================================

# Maximum number of different IK seeds tested
# for one Cartesian waypoint.
MAX_IK_ATTEMPTS = 500

# We do not want to run OMPL 100 times unnecessarily.
# Only collision-free IK configurations reach OMPL,
# and we cap how many of them are tested.
MAX_PLANNING_CANDIDATES = 10


# =========================================================
# Planning Scene publisher
# =========================================================

class ScenePublisher(Node):

    def __init__(self):

        super().__init__(
            "hanoi_executor_scene_publisher"
        )

        self.publisher = self.create_publisher(
            CollisionObject,
            "/collision_object",
            10,
        )

    def publish_initial_environment(self):

        objects = create_initial_environment()

        self.get_logger().info(
            "Publishing initial Hanoi environment..."
        )

        for collision_object in objects:

            self.publisher.publish(
                collision_object
            )

            self.get_logger().info(
                f"Published: {collision_object.id}"
            )

            time.sleep(0.05)

        self.get_logger().info(
            "Initial Hanoi environment published."
        )


# =========================================================
# Hanoi Executor
# =========================================================

class HanoiExecutor:

    def __init__(self):

        self.logger = rclpy.logging.get_logger(
            "hanoi_executor"
        )

        # =================================================
        # MoveIt configuration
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
            node_name="hanoi_executor_moveit_py",
            config_dict=moveit_config,
        )

        self.arm = (
            self.robot.get_planning_component(
                PLANNING_GROUP
            )
        )

        self.robot_model = (
            self.robot.get_robot_model()
        )

        self.planning_scene_monitor = (
            self.robot.get_planning_scene_monitor()
        )

        # =================================================
        # Planning Scene
        # =================================================

        self.scene_publisher = ScenePublisher()

        self.logger.info(
            "Waiting for Planning Scene subscriptions..."
        )

        time.sleep(1.0)

        self.scene_publisher.publish_initial_environment()

        self.logger.info(
            "Waiting for Planning Scene to process "
            "collision objects..."
        )

        time.sleep(1.0)

        # =================================================
        # Logical Hanoi state
        # =================================================

        self.pegs = {
            "peg_1": [
                "disk_1",
                "disk_2",
                "disk_3",
            ],
            "peg_2": [],
            "peg_3": [],
        }

        self.logger.info(
            "Hanoi executor initialized."
        )

        self.logger.info(
            f"Initial Hanoi state: {self.pegs}"
        )

    # =====================================================
    # Cartesian waypoint:
    #
    # IK search
    #       ↓
    # collision validation
    #       ↓
    # OMPL planning
    #       ↓
    # if planning fails:
    # try another IK configuration
    # =====================================================

    def move_to_position(
        self,
        x,
        y,
        z,
        label,
    ):

        self.logger.info(
            "--------------------------------------"
        )

        self.logger.info(
            f"Target: {label}"
        )

        self.logger.info(
            f"x={x:.3f}, "
            f"y={y:.3f}, "
            f"z={z:.3f}"
        )

        # =================================================
        # Cartesian target
        # =================================================

        pose = Pose()

        pose.position.x = x
        pose.position.y = y
        pose.position.z = z

        # Currently position-only IK.
        pose.orientation.x = 0.0
        pose.orientation.y = 0.0
        pose.orientation.z = 0.0
        pose.orientation.w = 1.0

        ik_solutions_found = 0
        collision_rejections = 0
        planning_candidates = 0

        # =================================================
        # Explore IK configuration space
        # =================================================

        for attempt in range(
            1,
            MAX_IK_ATTEMPTS + 1,
        ):

            # =============================================
            # Generate IK candidate and validate collision
            # =============================================

            with (
                self.planning_scene_monitor.read_only()
                as scene
            ):

                goal_state = RobotState(
                    self.robot_model
                )

                # -----------------------------------------
                # First seed:
                # actual robot configuration
                # -----------------------------------------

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

                # -----------------------------------------
                # Later seeds:
                # random configurations
                # -----------------------------------------

                else:

                    goal_state.set_to_random_positions()

                goal_state.update()

                # -----------------------------------------
                # Solve IK
                # -----------------------------------------

                ik_success = (
                    goal_state.set_from_ik(
                        PLANNING_GROUP,
                        pose,
                        TIP_LINK,
                    )
                )

                if not ik_success:
                    continue

                ik_solutions_found += 1

                goal_state.update()

                # -----------------------------------------
                # Collision check of goal state
                # -----------------------------------------

                in_collision = (
                    scene.is_state_colliding(
                        robot_state=goal_state,
                        joint_model_group_name=(
                            PLANNING_GROUP
                        ),
                        verbose=False,
                    )
                )

                if in_collision:

                    collision_rejections += 1
                    continue

            # =================================================
            # We now have one collision-free IK candidate.
            #
            # IMPORTANT:
            # planning occurs OUTSIDE the read-only scene lock.
            # =================================================

            planning_candidates += 1

            self.logger.info(
                f"Collision-free IK candidate "
                f"{planning_candidates} for {label} "
                f"found on IK attempt {attempt}."
            )

            # =================================================
            # Plan from CURRENT REAL STATE to this candidate
            # =================================================

            self.arm.set_start_state_to_current_state()

            self.arm.set_goal_state(
                robot_state=goal_state
            )

            self.logger.info(
                f"Trying OMPL planning for "
                f"{label} using candidate "
                f"{planning_candidates}..."
            )

            plan_result = self.arm.plan()

            # =================================================
            # Planner could not reach this IK configuration
            # =================================================

            if not plan_result:

                self.logger.warning(
                    f"Planning failed for IK candidate "
                    f"{planning_candidates} of {label}. "
                    "Searching for another IK configuration..."
                )

                if (
                    planning_candidates
                    >= MAX_PLANNING_CANDIDATES
                ):

                    break

                continue

            # =================================================
            # Valid IK + valid trajectory
            # =================================================

            self.logger.info(
                f"Valid IK + motion plan found "
                f"for {label}."
            )

            self.logger.info(
                f"Search statistics for {label}: "
                f"{attempt} IK attempts, "
                f"{ik_solutions_found} IK solutions, "
                f"{collision_rejections} collision "
                "rejections, "
                f"{planning_candidates} planning "
                "candidates."
            )

            # =================================================
            # Execute
            # =================================================

            self.logger.info(
                "Executing trajectory..."
            )

            self.robot.execute(
                plan_result.trajectory,
                controllers=[],
            )

            time.sleep(0.5)

            self.logger.info(
                f"Motion completed: {label}"
            )

            return True

        # =====================================================
        # No complete IK + planning solution
        # =====================================================

        self.logger.error(
            f"No executable solution found for "
            f"{label}."
        )

        self.logger.error(
            f"Search statistics: "
            f"{ik_solutions_found} IK solutions, "
            f"{collision_rejections} collision "
            "rejections, "
            f"{planning_candidates} collision-free "
            "IK candidates tested with OMPL."
        )

        return False

    # =====================================================
    # Attach
    # =====================================================

    def attach_disk(
        self,
        disk_name,
    ):

        self.logger.info(
            f"ATTACH requested: {disk_name}"
        )

        attached_object = (
            AttachedCollisionObject()
        )

        attached_object.link_name = TIP_LINK

        attached_object.object.id = disk_name

        attached_object.object.operation = (
            CollisionObject.ADD
        )

        attached_object.touch_links = [
            TIP_LINK
        ]

        with (
            self.planning_scene_monitor.read_write()
            as scene
        ):

            scene.process_attached_collision_object(
                attached_object
            )

            scene.current_state.update()

        self.logger.info(
            f"ATTACH completed: {disk_name}"
        )

        time.sleep(0.5)

    # =====================================================
    # Detach
    # =====================================================

    def detach_disk(
        self,
        disk_name,
    ):

        self.logger.info(
            f"DETACH requested: {disk_name}"
        )

        attached_object = (
            AttachedCollisionObject()
        )

        attached_object.link_name = TIP_LINK

        attached_object.object.id = disk_name

        attached_object.object.operation = (
            CollisionObject.REMOVE
        )

        with (
            self.planning_scene_monitor.read_write()
            as scene
        ):

            scene.process_attached_collision_object(
                attached_object
            )

            scene.current_state.update()

        self.logger.info(
            f"DETACH completed: {disk_name}"
        )

        time.sleep(0.5)

    # =====================================================
    # Pick geometry
    # =====================================================

    def get_disk_pick_position(
        self,
        disk_name,
        source_peg,
    ):

        source_level = (
            len(
                self.pegs[source_peg]
            )
            - 1
        )

        disk_z = disk_center_z(
            source_level
        )

        peg_x = (
            PEG_POSITIONS[
                source_peg
            ]["x"]
        )

        peg_y = (
            PEG_POSITIONS[
                source_peg
            ]["y"]
        )

        radius = (
            DISK_RADII[disk_name]
        )

        grasp_x = (
            peg_x
            - radius
            - SIDE_GAP
        )

        pregrasp_x = (
            grasp_x
            - PREGRASP_DISTANCE
        )

        return {
            "peg_x": peg_x,
            "peg_y": peg_y,
            "disk_z": disk_z,
            "radius": radius,
            "grasp_x": grasp_x,
            "pregrasp_x": pregrasp_x,
        }

    # =====================================================
    # Place geometry
    # =====================================================

    def get_disk_place_position(
        self,
        disk_name,
        destination_peg,
    ):

        destination_level = len(
            self.pegs[destination_peg]
        )

        disk_z = disk_center_z(
            destination_level
        )

        peg_x = (
            PEG_POSITIONS[
                destination_peg
            ]["x"]
        )

        peg_y = (
            PEG_POSITIONS[
                destination_peg
            ]["y"]
        )

        radius = (
            DISK_RADII[disk_name]
        )

        place_x = (
            peg_x
            - radius
            - SIDE_GAP
        )

        preplace_x = (
            place_x
            - PREGRASP_DISTANCE
        )

        return {
            "peg_x": peg_x,
            "peg_y": peg_y,
            "disk_z": disk_z,
            "radius": radius,
            "place_x": place_x,
            "preplace_x": preplace_x,
        }

    # =====================================================
    # Execute one logical Hanoi move
    # =====================================================

    def execute_move(
        self,
        disk_name,
        source_peg,
        destination_peg,
    ):

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"MOVE: {disk_name}: "
            f"{source_peg} -> {destination_peg}"
        )

        # =================================================
        # Validate logical state
        # =================================================

        if not self.pegs[source_peg]:

            raise RuntimeError(
                f"Illegal Hanoi state: "
                f"{source_peg} is empty."
            )

        if (
            self.pegs[source_peg][-1]
            != disk_name
        ):

            raise RuntimeError(
                f"Illegal Hanoi move: "
                f"{disk_name} is not the top disk "
                f"on {source_peg}."
            )

        # =================================================
        # Geometry
        # =================================================

        pick = self.get_disk_pick_position(
            disk_name,
            source_peg,
        )

        place = self.get_disk_place_position(
            disk_name,
            destination_peg,
        )

        self.logger.info(
            "Pick geometry:"
        )

        self.logger.info(
            f"  disk radius = "
            f"{pick['radius']:.3f}"
        )

        self.logger.info(
            f"  grasp = "
            f"({pick['grasp_x']:.3f}, "
            f"{pick['peg_y']:.3f}, "
            f"{pick['disk_z']:.3f})"
        )

        self.logger.info(
            "Place geometry:"
        )

        self.logger.info(
            f"  place = "
            f"({place['place_x']:.3f}, "
            f"{place['peg_y']:.3f}, "
            f"{place['disk_z']:.3f})"
        )

        # =================================================
        # 1. Source safe approach
        # =================================================

        if not self.move_to_position(
            pick["pregrasp_x"],
            pick["peg_y"],
            SAFE_Z,
            "source safe approach",
        ):
            return False

        # =================================================
        # 2. Descend next to disk
        # =================================================

        if not self.move_to_position(
            pick["pregrasp_x"],
            pick["peg_y"],
            pick["disk_z"],
            "source pre-grasp",
        ):
            return False

        # =================================================
        # 3. Horizontal grasp approach
        # =================================================

        if not self.move_to_position(
            pick["grasp_x"],
            pick["peg_y"],
            pick["disk_z"],
            "source grasp",
        ):
            return False

        # =================================================
        # 4. Attach
        # =================================================

        self.attach_disk(
            disk_name
        )

        # =================================================
        # 5. Retreat
        # =================================================

        if not self.move_to_position(
            pick["pregrasp_x"],
            pick["peg_y"],
            pick["disk_z"],
            "source retreat",
        ):
            return False

        # =================================================
        # 6. Lift
        # =================================================

        if not self.move_to_position(
            pick["pregrasp_x"],
            pick["peg_y"],
            SAFE_Z,
            "lift",
        ):
            return False

        # =================================================
        # 7. Move over destination
        # =================================================

        if not self.move_to_position(
            place["preplace_x"],
            place["peg_y"],
            SAFE_Z,
            "destination safe approach",
        ):
            return False

        # =================================================
        # 8. Lower
        # =================================================

        if not self.move_to_position(
            place["preplace_x"],
            place["peg_y"],
            place["disk_z"],
            "destination pre-place",
        ):
            return False

        # =================================================
        # 9. Insert disk
        # =================================================

        if not self.move_to_position(
            place["place_x"],
            place["peg_y"],
            place["disk_z"],
            "destination place",
        ):
            return False

        # =================================================
        # 10. Detach
        # =================================================

        self.detach_disk(
            disk_name
        )

        # =================================================
        # 11. Update logical state
        # =================================================

        moved_disk = (
            self.pegs[
                source_peg
            ].pop()
        )

        self.pegs[
            destination_peg
        ].append(
            moved_disk
        )

        self.logger.info(
            f"Updated Hanoi state: "
            f"{self.pegs}"
        )

        # =================================================
        # 12. Retreat after placement
        # =================================================

        if not self.move_to_position(
            place["preplace_x"],
            place["peg_y"],
            place["disk_z"],
            "destination retreat",
        ):
            return False

        self.logger.info(
            f"MOVE COMPLETED: "
            f"{disk_name}: "
            f"{source_peg} -> "
            f"{destination_peg}"
        )

        return True

    # =====================================================
    # Full Hanoi task
    # =====================================================

    def run(self):

        moves = solve_hanoi(
            NUM_DISKS,
            source="peg_1",
            destination="peg_3",
            auxiliary="peg_2",
        )

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            f"Hanoi solver generated "
            f"{len(moves)} moves."
        )

        self.logger.info(
            "======================================"
        )

        for index, move in enumerate(
            moves,
            start=1,
        ):

            (
                disk_name,
                source_peg,
                destination_peg,
            ) = move

            self.logger.info("")

            self.logger.info(
                "######################################"
            )

            self.logger.info(
                f"HANOI STEP "
                f"{index}/{len(moves)}"
            )

            self.logger.info(
                f"{disk_name}: "
                f"{source_peg} -> "
                f"{destination_peg}"
            )

            self.logger.info(
                "######################################"
            )

            success = self.execute_move(
                disk_name,
                source_peg,
                destination_peg,
            )

            if not success:

                self.logger.error(
                    "======================================"
                )

                self.logger.error(
                    "HANOI EXECUTION FAILED"
                )

                self.logger.error(
                    f"Stopped at step {index}: "
                    f"{disk_name}: "
                    f"{source_peg} -> "
                    f"{destination_peg}"
                )

                self.logger.error(
                    f"Current logical state: "
                    f"{self.pegs}"
                )

                self.logger.error(
                    "======================================"
                )

                return

        self.logger.info(
            "======================================"
        )

        self.logger.info(
            "ALL HANOI MOVES COMPLETED"
        )

        self.logger.info(
            f"Final Hanoi state: "
            f"{self.pegs}"
        )

        self.logger.info(
            "======================================"
        )


def main(args=None):

    rclpy.init(
        args=args
    )

    executor = HanoiExecutor()

    executor.run()

    executor.scene_publisher.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
