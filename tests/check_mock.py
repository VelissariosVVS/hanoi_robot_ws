"""Exercise the Galactic controller and MoveIt in an isolated mock container."""

import math
import os
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


def check(node):
    def wait(future, timeout=10):
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError('ROS response timed out')
        return future.result()

    def execute(name, action, goal):
        client = ActionClient(node, action, name)
        try:
            if not client.wait_for_server(timeout_sec=20):
                raise TimeoutError(name)
            handle = wait(client.send_goal_async(goal))
            if not handle.accepted:
                raise RuntimeError(f'{name} rejected goal')
            response = wait(handle.get_result_async(), 30)
            if response.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f'{name} failed: {response.result}')
            return response.result
        finally:
            client.destroy()

    controllers = node.create_client(ListControllers, '/controller_manager/list_controllers')
    if not controllers.wait_for_service(timeout_sec=20):
        raise TimeoutError('No controller manager')
    deadline = time.monotonic() + 20
    while True:
        states = {c.name: c.state for c in wait(controllers.call_async(
            ListControllers.Request())).controller}
        if all(states.get(c) == 'active' for c in ('arm_controller', 'hand_controller', 'joint_state_broadcaster')):
            break
        if time.monotonic() > deadline:
            raise RuntimeError(f'Controllers failed to activate: {states}')
        time.sleep(0.2)
    print('Active controllers', states)

    model = ET.parse('src/hanoi_robot_description/urdf/myarm_300_pi.urdf')
    joints = [j.get('name') for j in model.findall("joint[@type='revolute']")]
    if len(set(joints)) != 7:
        raise ValueError(joints)
    positions = {}

    def receive(msg):
        positions.clear()
        positions.update(zip(msg.name, msg.position))

    node.create_subscription(JointState, '/joint_states', receive, qos_profile_sensor_data)

    def verify(target, names=joints):
        positions.clear()
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if all(math.isclose(positions.get(j, math.nan), p, abs_tol=0.001)
                   for j, p in zip(names, target)):
                print('Verified joint positions', positions)
                return
        raise RuntimeError(f'Expected {target}, received {positions}')

    verify([0.0] * 7)
    target = [0.01, 0.02, 0.03, -0.04, 0.05, 0.06, 0.07]
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = joints
    point = JointTrajectoryPoint(positions=target)
    point.time_from_start.sec = 2
    goal.trajectory.points = [point]
    result = execute('/arm_controller/follow_joint_trajectory', FollowJointTrajectory, goal)
    if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
        raise RuntimeError(result.error_string)
    verify(target)

    def plan_and_execute(group, names, target):
        move = MoveGroup.Goal()
        move.request.group_name = group
        move.request.start_state.is_diff = True
        move.request.allowed_planning_time = 5.0
        move.request.num_planning_attempts = 3
        move.request.max_velocity_scaling_factor = 0.5
        move.request.max_acceleration_scaling_factor = 0.5
        move.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=position, tolerance_above=0.0005,
                            tolerance_below=0.0005, weight=1.0) for j, position in zip(names, target)])]
        move.planning_options.plan_only = False
        move.planning_options.planning_scene_diff.is_diff = True
        move.planning_options.planning_scene_diff.robot_state.is_diff = True
        result = execute('/move_action', MoveGroup, move)
        if (result.error_code.val != MoveItErrorCodes.SUCCESS or
                not result.planned_trajectory.joint_trajectory.points):
            raise RuntimeError(f'MoveIt planning failed: {result.error_code}')
        verify(target, names)

    plan_and_execute('arm', joints, [0.0] * 7)
    srdf = ET.parse('src/hanoi_moveit_config/config/myarm_300_pi.srdf')
    home = {j.get('name'): float(j.get('value'))
            for j in srdf.findall("group_state[@name='home']/joint")}
    plan_and_execute('arm', joints, [home[j] for j in joints])
    jaw = ['gripperbase_to_armgearright']
    verify([-1.383997582760], jaw)
    plan_and_execute('thor_gripper', jaw, [-0.8])
    plan_and_execute('thor_gripper', jaw, [-1.383997582760])


if __name__ == '__main__':
    if (os.environ.get('ROS_DISTRO') != 'galactic' or
            {p.name for p in Path('/sys/class/net').iterdir()} != {'lo'}):
        raise SystemExit('Run in the Galactic container with --network none')
    rclpy.init()
    node = rclpy.create_node('check_mock')
    try:
        check(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
