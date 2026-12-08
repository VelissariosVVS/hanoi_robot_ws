from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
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
    scene = Node(
        package="hanoi_moveit_config",
        executable="hanoi_scene.py",
        parameters=[{"empty_board": True}],
        output="screen",
    )
    task = Node(
        package="hanoi_task_planning",
        executable="small_ring_transfer",
        output="screen",
        parameters=[config.to_dict(), {
            "use_sim_time": False,
            "dry_run": True,
            "initial_pose": ParameterValue(LaunchConfiguration("initial_pose"), value_type=str),
            "start_angles": ParameterValue(LaunchConfiguration("start_angles"), value_type=str),
            "peg_clearance": ParameterValue(LaunchConfiguration("peg_clearance"), value_type=float),
        }],
    )

    def on_scene_exit(event, _context):
        if event.returncode == 0:
            return [task]
        return [LogInfo(msg="The empty-board Hanoi scene did not load.")]

    return LaunchDescription([
        DeclareLaunchArgument("start_angles", description="Seven measured angles in degrees"),
        DeclareLaunchArgument(
            "initial_pose", default_value="",
            description="Optional named MoveIt arm pose to visit before transfer 1",
        ),
        DeclareLaunchArgument(
            "peg_clearance", default_value="0.0",
            description="Additional horizontal offset away from pegs in metres",
        ),
        RegisterEventHandler(OnProcessExit(target_action=scene, on_exit=on_scene_exit)),
        scene,
    ])
