import os
import shlex
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    description_share = Path(
        get_package_share_directory("hanoi_robot_description")
    )
    moveit_share = Path(get_package_share_directory("hanoi_moveit_config"))
    gazebo_share = Path(get_package_share_directory("ros_gz_sim"))

    moveit_config = (
        MoveItConfigsBuilder(
            "myarm_300_pi",
            package_name="hanoi_moveit_config",
        )
        .robot_description(
            file_path="config/myarm_300_pi.gazebo.urdf.xacro"
        )
        .to_moveit_configs()
    )

    # Allow Gazebo to resolve package://hanoi_robot_description/... meshes.
    resource_path = os.pathsep.join(
        filter(
            None,
            [
                str(description_share.parent),
                str(moveit_share.parent),
                os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
            ],
        )
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(gazebo_share / "launch/gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": "-r " + shlex.quote(str(moveit_share / "config/hanoi_world.sdf")),
            "on_exit_shutdown": "true",
        }.items(),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/world/hanoi/set_pose@ros_gz_interfaces/srv/SetEntityPose",
        ],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            moveit_config.robot_description,
            {"use_sim_time": True},
        ],
        output="screen",
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "myarm_300_pi",
            "-topic", "/robot_description",
        ],
        output="screen",
    )

    controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "arm_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "120",
        ],
        output="screen",
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH",
            resource_path,
        ),
        gazebo,
        clock_bridge,
        robot_state_publisher,
        spawn_robot,
        controller_spawner,
    ])