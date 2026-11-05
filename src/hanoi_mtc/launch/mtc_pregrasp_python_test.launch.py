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

    mtc_pregrasp_python_test_node = Node(
        package="hanoi_mtc",
        executable="mtc_pregrasp_python_test.py",
        name="mtc_pregrasp_python_test",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
        ],
    )

    return LaunchDescription([
        mtc_pregrasp_python_test_node,
    ])
