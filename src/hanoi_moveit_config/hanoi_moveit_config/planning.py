from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command, FindExecutable
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml


CONFIG = Path(get_package_share_directory("hanoi_moveit_config")) / "config"
URDF = Path(get_package_share_directory("hanoi_robot_description")) / "urdf"


def load_yaml(name):
    with (CONFIG / name).open() as stream:
        return yaml.safe_load(stream)


def robot_description(thor_mappings=None):
    if thor_mappings is None:
        return {"robot_description": xacro.process_file(str(URDF / "myarm_300_pi.urdf")).toxml()}
    command = [FindExecutable(name="xacro"), " ", str(URDF / "myarm_300_pi.thor.urdf.xacro")]
    for name, value in thor_mappings.items():
        command.extend([" ", name, ":=", value])
    return {"robot_description": ParameterValue(Command(command), value_type=str)}


def semantic_description(thor=False):
    if thor:
        return xacro.process_file(str(CONFIG / "myarm_300_pi.thor.srdf.xacro")).toxml()
    return (CONFIG / "myarm_300_pi.srdf").read_text()


def planning_parameters(thor_mappings=None):
    ompl = {
        "planning_plugin": "ompl_interface/OMPLPlanner",
        "request_adapters": " ".join(
            "default_planner_request_adapters/" + adapter
            for adapter in (
                "AddTimeOptimalParameterization",
                "FixWorkspaceBounds",
                "FixStartStateBounds",
                "FixStartStateCollision",
                "FixStartStatePathConstraints",
            )
        ),
        "start_state_max_bounds_error": 0.1,
        "arm": {
            "default_planner_config": "RRTConnectkConfigDefault",
            "planner_configs": ["RRTConnectkConfigDefault"],
        },
        "planner_configs": {"RRTConnectkConfigDefault": {"type": "geometric::RRTConnect"}},
    }
    joint_limits = load_yaml("joint_limits.yaml")
    if thor_mappings is not None:
        ompl["thor_gripper"] = ompl["arm"]
        # Acceleration limits in rad/s² for the powered joint and five mimic joints.
        jaw_joints = (
            "gripperbase_to_armgearright", "gripperbase_to_armgearleft",
            "gripperbase_to_armsimpleright", "gripperbase_to_armsimpleleft",
            "armgearright_to_fingerright", "armgearleft_to_fingerleft",
        )
        limits = joint_limits["joint_limits"]
        limits.update({
            joint: {"has_acceleration_limits": True, "max_acceleration": 2.0}
            for joint in jaw_joints
        })
    return {
        **robot_description(thor_mappings),
        "robot_description_semantic": semantic_description(thor_mappings is not None),
        "robot_description_kinematics": load_yaml("kinematics.yaml"),
        "robot_description_planning": joint_limits,
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl,
        "use_sim_time": False,
    }
