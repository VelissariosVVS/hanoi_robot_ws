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

    ik_orientation_scan_node = Node(
        package="hanoi_mtc",
        executable="ik_orientation_scan",
        name="ik_orientation_scan",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": True,
            },
        ],
    )

    return LaunchDescription([
        ik_orientation_scan_node,
    ])
