import os

import rclpy

from rclpy.logging import get_logger
from geometry_msgs.msg import PoseStamped

from ament_index_python.packages import get_package_share_directory

from moveit.planning import MoveItPy
from moveit_configs_utils import MoveItConfigsBuilder


def main(args=None):

    rclpy.init(args=args)

    logger = get_logger('move_above_disk')

    # --------------------------------------------------
    # Find installed MoveIt configuration package
    # --------------------------------------------------

    moveit_config_share = get_package_share_directory(
        'hanoi_moveit_config'
    )

    moveit_cpp_config = os.path.join(
        moveit_config_share,
        'config',
        'moveit_cpp.yaml'
    )

    # --------------------------------------------------
    # Build complete MoveIt configuration
    # --------------------------------------------------

    moveit_config = (
        MoveItConfigsBuilder(
            robot_name='myarm_300_pi',
            package_name='hanoi_moveit_config'
        )
        .planning_pipelines(
            pipelines=['ompl'],
            default_planning_pipeline='ompl'
        )
        .moveit_cpp(
            file_path=moveit_cpp_config
        )
        .to_moveit_configs()
        .to_dict()
    )

    logger.info('MoveIt configuration loaded.')

    # --------------------------------------------------
    # Initialize MoveItPy
    # --------------------------------------------------

    robot = MoveItPy(
        node_name='hanoi_moveit_py',
        config_dict=moveit_config
    )

    arm = robot.get_planning_component('arm')

    logger.info('MoveItPy initialized.')

    # --------------------------------------------------
    # Current robot position = start state
    # --------------------------------------------------

    arm.set_start_state_to_current_state()

    # --------------------------------------------------
    # Target pose ABOVE disk_3
    #
    # peg_1:
    # x =  0.25
    # y = -0.15
    #
    # z = 0.15 keeps us above the stack for this test.
    # --------------------------------------------------

    target = PoseStamped()

    target.header.frame_id = 'base'
    
    target.pose.position.x = 0.25
    target.pose.position.y = -0.15
    target.pose.position.z = 0.30

    # Temporary tool orientation.
    # We will tune this if IK cannot reach the target.
    target.pose.orientation.x = 0.0
    target.pose.orientation.y = 0.0
    target.pose.orientation.z = 1.0
    target.pose.orientation.w = 0.0

    # joint7 is currently the tip of our MoveIt chain.
    arm.set_goal_state(
        pose_stamped_msg=target,
        pose_link='joint7'
    )

    logger.info('Planning to pose above disk_3...')

    # --------------------------------------------------
    # PLAN
    # --------------------------------------------------

    plan_result = arm.plan()

    if not plan_result:
        logger.error('Planning failed.')
        rclpy.shutdown()
        return

    logger.info('Planning succeeded.')

    # --------------------------------------------------
    # EXECUTE
    # --------------------------------------------------

    logger.info('Executing trajectory...')

    robot.execute(
        plan_result.trajectory,
        controllers=[]
    )

    logger.info('Execution finished.')

    rclpy.shutdown()


if __name__ == '__main__':
    main()
