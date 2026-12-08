from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder(
            "myarm_300_pi",
            package_name="hanoi_moveit_config",
        )
        .robot_description(
            file_path="config/myarm_300_pi.gazebo.urdf.xacro"
        )
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    task_node = Node(
        package="hanoi_task_planning",
        executable="small_ring_transfer",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": True},
        ],
    )

    return LaunchDescription([task_node])