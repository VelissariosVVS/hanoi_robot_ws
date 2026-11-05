from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    use_sim_time = LaunchConfiguration(
        "use_sim_time",
        default=True,
    )

    gz_args = LaunchConfiguration(
        "gz_args",
        default="",
    )

    hanoi_world = PathJoinSubstitution(
        [
            FindPackageShare("hanoi_robot_description"),
            "worlds",
            "hanoi_world.sdf",
        ]
    )

    robot_description_content = Command(
        [
            PathJoinSubstitution(
                [FindExecutable(name="xacro")]
            ),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("hanoi_robot_description"),
                    "urdf",
                    "myarm_300_pi_gazebo.urdf",
                ]
            ),
        ]
    )

    robot_description = {
        "robot_description": ParameterValue(
            robot_description_content,
            value_type=str,
        )
    }

    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare("hanoi_moveit_config"),
            "config",
            "gazebo_controllers.yaml",
        ]
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            robot_description,
            {
                "use_sim_time": use_sim_time,
            },
        ],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "myarm_300_pi",
            "-allow_renaming",
            "true",
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
        ],
        output="screen",
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--param-file",
            robot_controllers,
        ],
        output="screen",
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
        ],
        output="screen",
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("ros_gz_sim"),
                        "launch",
                        "gz_sim.launch.py",
                    ]
                )
            ]
        ),
        launch_arguments=[
            (
                "gz_args",
                [
                    gz_args,
                    " -r -v 1 ",
                    hanoi_world,
                ],
            )
        ],
    )

    start_joint_state_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[
                joint_state_broadcaster_spawner,
            ],
        )
    )

    start_arm_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[
                arm_controller_spawner,
            ],
        )
    )

    return LaunchDescription(
        [
            gazebo,
            start_joint_state_broadcaster,
            start_arm_controller,
            bridge,
            robot_state_publisher,
            spawn_robot,
            DeclareLaunchArgument(
                "use_sim_time",
                default_value=use_sim_time,
                description="Use Gazebo simulation clock",
            ),
        ]
    )
