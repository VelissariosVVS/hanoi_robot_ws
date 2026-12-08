"""MoveIt service calls for the empty-board puzzle export and segment checks."""

import hashlib
import json

import rclpy
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rosidl_runtime_py.convert import message_to_ordereddict

FIXTURES = {"supporting_surface", "robot_platform", "hanoi_table",
            "peg_left", "peg_middle", "peg_right"}


def service(node, srv_type, name):
    client = node.create_client(srv_type, name)
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError(f"Service unavailable: {name}")
    return client


def call(node, client, request):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5)
    if not future.done() or future.result() is None:
        raise RuntimeError(f"Service request timed out: {client.srv_name}")
    return future.result()


def scene_digest(node):
    client = service(node, GetPlanningScene, "/get_planning_scene")
    request = GetPlanningScene.Request()
    request.components.components = (
        PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        | PlanningSceneComponents.OCTOMAP
    )
    scene = call(node, client, request).scene
    objects = scene.world.collision_objects
    if {obj.id for obj in objects} != FIXTURES or scene.robot_state.attached_collision_objects:
        raise ValueError("Expected exactly the six empty-board fixtures and no attached objects")
    geometry = {
        "fixtures": [message_to_ordereddict(obj) for obj in sorted(objects, key=lambda obj: obj.id)],
        "collision_matrix": message_to_ordereddict(scene.allowed_collision_matrix),
        "octomap": message_to_ordereddict(scene.world.octomap),
    }
    node.destroy_client(client)
    return hashlib.sha256(json.dumps(geometry, sort_keys=True, allow_nan=False).encode()).hexdigest()
