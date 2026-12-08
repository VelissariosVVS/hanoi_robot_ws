from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    package_share = Path(
        get_package_share_directory("hanoi_moveit_config")
    )

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(package_share / "launch/move_group.launch.py")
        ),
        launch_arguments={
            "allow_trajectory_execution": "true",
            "capabilities": (
                "move_group/ExecuteTaskSolutionCapability"
            ),
        }.items(),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(package_share / "launch/moveit_rviz.launch.py")
        ),
    )

    return LaunchDescription([
        SetParameter(name="use_sim_time", value=True),
        move_group,
        rviz,
        Node(
            package="hanoi_moveit_config",
            executable="hanoi_scene.py",
            output="screen",
        ),
    ])