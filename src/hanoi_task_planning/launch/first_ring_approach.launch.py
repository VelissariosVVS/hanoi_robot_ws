from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from hanoi_moveit_config.planning import planning_parameters


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("start_angles", description="Seven measured angles in degrees"),
        Node(
            package="hanoi_task_planning",
            executable="small_ring_transfer",
            output="screen",
            parameters=[planning_parameters(), {
                "use_sim_time": False,
                "approach_only": True,
                "start_angles": ParameterValue(LaunchConfiguration("start_angles"), value_type=str),
            }],
        ),
    ])
