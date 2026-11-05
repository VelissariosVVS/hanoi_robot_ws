from launch import LaunchDescription
from launch_ros.actions import Node

from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    moveit_config = (
        MoveItConfigsBuilder(
            "myarm_300_pi",
            package_name="hanoi_moveit_config",
        )
        .to_moveit_configs()
    )

    descend_test = Node(
        package="hanoi_mtc",
        executable="pregrasp_cartesian_descend_test",
        name="pregrasp_cartesian_descend_test",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            {
                "use_sim_time": True
            },
        ],
    )

    return LaunchDescription(
        [
            descend_test
        ]
    )
