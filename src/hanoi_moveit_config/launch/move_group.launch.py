from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from hanoi_moveit_config.planning import CONFIG, load_yaml, planning_parameters


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("local_mock", default_value="true",
                              description="Start the mock controller on this host"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("allow_execution", default_value="true"),
        DeclareLaunchArgument("thor", default_value=LaunchConfiguration("local_mock")),
        OpaqueFunction(function=launch_nodes),
    ])


def launch_nodes(context):
    thor = IfCondition(LaunchConfiguration("thor")).evaluate(context)
    parameters = planning_parameters({} if thor else None)
    controllers = load_yaml("moveit_controllers.yaml")
    if thor:
        controllers["moveit_simple_controller_manager"]["controller_names"].append("hand_controller")
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("hanoi_robot_description"), "launch",
                "myarm_mock_control.launch.py",
            ])),
            condition=IfCondition(LaunchConfiguration("local_mock")),
        ),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": parameters["robot_description"]}], output="screen"),
        Node(
            package="moveit_ros_move_group", executable="move_group", output="screen",
            parameters=[parameters, controllers, {
                "allow_trajectory_execution": ParameterValue(
                    LaunchConfiguration("allow_execution"), value_type=bool),
                "moveit_manage_controllers": False,
                "publish_planning_scene": True,
                "publish_geometry_updates": True,
                "publish_state_updates": True,
                "publish_transforms_updates": True,
            }],
        ),
        Node(package="rviz2", executable="rviz2", output="screen",
             condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", str(CONFIG / "moveit.rviz")], parameters=[parameters]),
    ]
