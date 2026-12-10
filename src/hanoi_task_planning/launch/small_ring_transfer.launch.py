from launch import LaunchDescription
from launch.actions import LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

from hanoi_moveit_config.planning import planning_parameters


def generate_launch_description():
    scene = Node(package="hanoi_moveit_config", executable="hanoi_scene.py", output="screen")
    task = Node(package="hanoi_task_planning", executable="small_ring_transfer",
                parameters=[planning_parameters()], output="screen")

    def on_scene_exit(event, _context):
        if event.returncode == 0:
            return [task]
        return [LogInfo(msg="The loaded-board Hanoi scene did not load.")]

    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(target_action=scene, on_exit=on_scene_exit)),
        scene,
    ])
