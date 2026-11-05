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

    collision_aware_ik_node = Node(
        package="hanoi_mtc",
        executable="collision_aware_ik_test",
        name="collision_aware_ik_test",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": True,
            },
        ],
    )

    return LaunchDescription([
        collision_aware_ik_node,
    ])
