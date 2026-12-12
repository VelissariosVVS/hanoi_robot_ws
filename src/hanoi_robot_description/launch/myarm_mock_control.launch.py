from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    controllers_file = LaunchConfiguration("controllers_file")
    model = PathJoinSubstitution([
        FindPackageShare("hanoi_robot_description"),
        "urdf",
        "myarm_300_pi.galactic_mock.urdf.xacro",
    ])
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", model, " thor:=", LaunchConfiguration("thor")]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument("thor", default_value="false"),
        DeclareLaunchArgument("controllers_file", default_value=PathJoinSubstitution([
            FindPackageShare("hanoi_robot_description"), "config", "myarm_mock_controllers.yaml",
        ])),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[{"robot_description": robot_description}, controllers_file],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster"],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["arm_controller"],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["hand_controller"],
            condition=IfCondition(LaunchConfiguration("thor")),
            output="screen",
        ),
    ])
