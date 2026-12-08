from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    config = (
        MoveItConfigsBuilder("myarm_300_pi", package_name="hanoi_moveit_config")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    return LaunchDescription([
        DeclareLaunchArgument("start_angles", description="Seven measured angles in degrees"),
        Node(
            package="hanoi_task_planning",
            executable="small_ring_transfer",
            output="screen",
            parameters=[config.to_dict(), {
                "use_sim_time": False,
                "approach_only": True,
                "start_angles": ParameterValue(LaunchConfiguration("start_angles"), value_type=str),
            }],
        ),
    ])
