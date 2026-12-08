"""Plan the loaded-board Hanoi task and play the result in RViz."""
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder
import yaml


def generate_launch_description():
    task_share = Path(get_package_share_directory("hanoi_task_planning"))
    arm_share = Path(get_package_share_directory("hanoi_robot_description"))
    config = (
        MoveItConfigsBuilder("myarm_300_pi", package_name="hanoi_moveit_config")
        .robot_description(
            file_path=str(arm_share / "urdf/myarm_300_pi.thor.urdf.xacro"),
            mappings={
                "thor_mount_yaw": LaunchConfiguration("thor_mount_yaw"),
                "robot_platform_height": LaunchConfiguration("robot_platform_height"),
            },
        )
        .robot_description_semantic(file_path="config/myarm_300_pi.thor.srdf.xacro")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    # Animation limits in rad/s² for the powered joint and five mimic joints.
    jaw_joints = (
        "gripperbase_to_armgearright", "gripperbase_to_armgearleft",
        "gripperbase_to_armsimpleright", "gripperbase_to_armsimpleleft",
        "armgearright_to_fingerright", "armgearleft_to_fingerleft",
    )
    limits = config.joint_limits["robot_description_planning"]["joint_limits"]
    limits.update({
        joint: {"has_acceleration_limits": True, "max_acceleration": 2.0}
        for joint in jaw_joints
    })
    home = yaml.safe_load(
        (config.package_path / "config/initial_positions.yaml").read_text()
    )["initial_positions"]
    semantic = ElementTree.fromstring(config.robot_description_semantic["robot_description_semantic"])
    let = semantic.find("group_state[@name='let']/joint")
    home[let.attrib["name"]] = float(let.attrib["value"])
    reference = home | {
        joint.attrib["name"]: float(joint.attrib["value"])
        for joint in semantic.findall("group_state[@name='thor_start']/joint")
    }
    plan = LaunchConfiguration("plan")
    playback_rate = LaunchConfiguration("playback_rate")
    scene = Node(
        package="hanoi_moveit_config", executable="hanoi_scene.py",
        parameters=[{
            "robot_platform_height": ParameterValue(
                LaunchConfiguration("robot_platform_height"), value_type=float,
            ),
            "board_removed": ParameterValue(LaunchConfiguration("board_removed"), value_type=bool),
        }],
        output="screen",
    )
    task = Node(
        package="hanoi_task_planning", executable="small_ring_transfer",
        parameters=[config.to_dict(), {
            "thor_gripper": True,
            "home_only": ParameterValue(LaunchConfiguration("home_only"), value_type=bool),
            "home_via": ParameterValue(LaunchConfiguration("home_via"), value_type=bool),
            "test_descent": ParameterValue(LaunchConfiguration("test_descent"), value_type=float),
            "test_lift": ParameterValue(LaunchConfiguration("test_lift"), value_type=float),
            "board_removed": ParameterValue(LaunchConfiguration("board_removed"), value_type=bool),
            "home_retreat": ParameterValue(LaunchConfiguration("home_retreat"), value_type=float),
            "approach_only": ParameterValue(LaunchConfiguration("approach_only"), value_type=bool),
            "thor_approach_yaw": ParameterValue(
                LaunchConfiguration("thor_approach_yaw"), value_type=float,
            ),
            "start_angles": ParameterValue(LaunchConfiguration("start_angles"), value_type=str),
        }], output="screen", condition=IfCondition(plan),
    )

    def on_scene_exit(event, _context):
        if event.returncode == 0:
            return [task]
        return [LogInfo(msg="The Hanoi scene did not load.")]

    return LaunchDescription([
        DeclareLaunchArgument("robot_platform_height", default_value="0.017",
                              description="Robot mounting surface height above the floor in metres"),
        DeclareLaunchArgument("thor_mount_yaw", default_value="0.814370628981",
                              description="Gripper mounting rotation around the flange Z axis in radians"),
        DeclareLaunchArgument("thor_approach_yaw", default_value="0.0",
                              description="First Thor grasp yaw in radians in approach_only mode"),
        DeclareLaunchArgument("approach_only", default_value="false",
                              description="Plan only the first approach from measured joint angles"),
        DeclareLaunchArgument("home_only", default_value="false",
                              description="Plan only the move from measured joint angles to thor_start"),
        DeclareLaunchArgument("board_removed", default_value="false",
                              description="Model the table, pegs and rings as physically removed for a home move"),
        DeclareLaunchArgument("home_retreat", default_value="0.0",
                              description="Vertical retreat in metres before the home move"),
        DeclareLaunchArgument("home_via", default_value="false",
                              description="Visit the named Thor intermediate pose before returning to thor_start"),
        DeclareLaunchArgument("test_descent", default_value="0.0",
                              description="Standalone vertical clearance descent in metres from start_angles"),
        DeclareLaunchArgument("test_lift", default_value="0.0",
                              description="Standalone vertical clearance lift in metres from start_angles"),
        DeclareLaunchArgument("start_angles", default_value="",
                              description="Seven measured joint angles in degrees for approach or home"),
        DeclareLaunchArgument("plan", default_value="true",
                              description="Plan after the scene loads"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("playback_rate", default_value="4.0",
                              description="RViz playback speed multiplier"),
        Node(package="hanoi_task_planning", executable="thor_rviz_playback.py",
             parameters=[{"playback_rate": ParameterValue(playback_rate, value_type=float)}],
             output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[config.robot_description], condition=IfCondition(plan),
             remappings=[("joint_states", "thor_preview/joint_states")]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[config.robot_description], condition=UnlessCondition(plan)),
        Node(package="joint_state_publisher", executable="joint_state_publisher",
             parameters=[config.robot_description, {"zeros": reference}],
             condition=IfCondition(plan)),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             parameters=[config.robot_description, {"zeros": reference}],
             condition=UnlessCondition(plan)),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[config.to_dict(), {"allow_trajectory_execution": False}]),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", str(task_share / "config/thor_hanoi_preview.rviz")],
             parameters=[config.robot_description]),
        RegisterEventHandler(OnProcessExit(target_action=scene, on_exit=on_scene_exit)),
        scene,
    ])
