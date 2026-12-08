#!/usr/bin/env python3
"""Loop the planned arm, jaw and disk motions in RViz."""
from bisect import bisect_right
from copy import deepcopy
from time import monotonic

from moveit_msgs.msg import CollisionObject, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from moveit_task_constructor_msgs.msg import Solution
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from visualization_msgs.msg import Marker, MarkerArray


RINGS = {'ring_large', 'ring_medium', 'ring_small'}
MIMIC_JOINTS = {
    'gripperbase_to_armgearleft', 'gripperbase_to_armsimpleright',
    'gripperbase_to_armsimpleleft', 'armgearright_to_fingerright',
    'armgearleft_to_fingerleft',
}
RING_MESHES = 'package://hanoi_moveit_config/config/meshes/'


class Playback(Node):
    def __init__(self):
        super().__init__('thor_rviz_playback')
        self.rate = self.declare_parameter('playback_rate', 4.0).value
        if not 0.0 < self.rate <= 20.0:
            raise ValueError('playback_rate must be between 0 and 20')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.joints = self.create_publisher(JointState, 'thor_preview/joint_states', 10)
        self.markers = self.create_publisher(MarkerArray, 'thor_preview/markers', latched)
        self.create_subscription(Solution, 'solution', self.load_solution, 10)
        self.create_subscription(JointState, 'joint_states', self.relay_start, 10)
        self.get_scene = self.create_client(GetPlanningScene, 'get_planning_scene')
        self.scene_request = None
        self.base_markers = {}
        self.segments = []
        self.start_positions = {}
        self.index = 0
        self.started = monotonic()
        self.create_timer(1 / 30, self.tick)
        self.create_timer(0.5, self.load_static_scene)

    def relay_start(self, state):
        if not self.segments:
            self.joints.publish(state)

    def load_static_scene(self):
        if self.base_markers or not self.get_scene.service_is_ready():
            return
        if self.scene_request is None:
            request = GetPlanningScene.Request()
            request.components.components = (
                PlanningSceneComponents.WORLD_OBJECT_GEOMETRY | PlanningSceneComponents.OBJECT_COLORS
            )
            self.scene_request = self.get_scene.call_async(request)
        elif self.scene_request.done():
            response = self.scene_request.result()
            self.scene_request = None
            if response and RINGS.issubset(obj.id for obj in response.scene.world.collision_objects):
                self.load_markers(response.scene)
                self.visible_markers = deepcopy(self.base_markers)
                self.publish_markers()

    def load_markers(self, scene):
        colors = {entry.id: entry.color for entry in scene.object_colors}
        markers = {}
        for obj in scene.world.collision_objects:
            marker = Marker()
            marker.header.frame_id = 'world'
            marker.ns = 'hanoi'
            marker.id = len(markers)
            marker.pose = obj.pose
            marker.color = colors[obj.id]
            marker.frame_locked = True
            if obj.id in RINGS:
                marker.type = Marker.MESH_RESOURCE
                marker.mesh_resource = RING_MESHES + obj.id + '.stl'
                marker.scale.x = marker.scale.y = marker.scale.z = 1.0
            elif obj.primitives:
                shape = obj.primitives[0]
                if shape.type == SolidPrimitive.BOX:
                    marker.type = Marker.CUBE
                    marker.scale.x, marker.scale.y, marker.scale.z = shape.dimensions
                elif shape.type == SolidPrimitive.CYLINDER:
                    marker.type = Marker.CYLINDER
                    marker.scale.z, radius = shape.dimensions
                    marker.scale.x = marker.scale.y = 2 * radius
                else:
                    continue
            else:
                continue
            markers[obj.id] = marker
        self.base_markers = markers

    def publish_markers(self):
        self.markers.publish(MarkerArray(markers=list(self.visible_markers.values())))

    def load_solution(self, solution):
        if not RINGS.issubset(obj.id for obj in solution.start_scene.world.collision_objects):
            return
        self.load_markers(solution.start_scene)
        initial = solution.start_scene.robot_state.joint_state
        self.start_positions = dict(zip(initial.name, initial.position))
        self.segments = list(solution.sub_trajectory)
        self.reset(monotonic())
        self.get_logger().info('Playing the seven-move Hanoi solution in RViz.')

    def reset(self, now):
        self.positions = self.start_positions.copy()
        self.visible_markers = deepcopy(self.base_markers)
        self.publish_markers()
        self.index = 0
        self.started = now
        self.finished = None
        self.points = None

    def apply_scene(self, scene):
        changed = False
        for body in scene.robot_state.attached_collision_objects:
            obj = body.object
            if obj.id in RINGS and obj.operation == CollisionObject.ADD:
                marker = self.visible_markers[obj.id]
                marker.header.frame_id = body.link_name
                marker.pose = obj.pose
                changed = True
        for obj in scene.world.collision_objects:
            if obj.id in RINGS and obj.operation != CollisionObject.REMOVE:
                marker = self.visible_markers[obj.id]
                marker.header.frame_id = 'world'
                marker.pose = obj.pose
                changed = True
        if changed:
            self.publish_markers()

    def tick(self):
        if not self.segments:
            return
        now = monotonic()
        if self.finished is not None and now - self.finished >= 2.0:
            self.reset(now)
        while self.index < len(self.segments):
            segment = self.segments[self.index]
            trajectory = segment.trajectory.joint_trajectory
            if trajectory.points:
                if self.points is None:
                    self.points = trajectory.points
                    self.times = [
                        point.time_from_start.sec + point.time_from_start.nanosec / 1e9
                        for point in self.points
                    ]
                    jaw = 'gripperbase_to_armgearright' in trajectory.joint_names
                    self.duration = max(self.times[-1] / self.rate, 0.65 if jaw else 0.0)
                elapsed = now - self.started
                if elapsed < self.duration:
                    t = self.times[-1] * elapsed / self.duration
                    right = bisect_right(self.times, t)
                    if 0 < right < len(self.points):
                        weight = (t - self.times[right - 1]) / (self.times[right] - self.times[right - 1])
                        values = [a + (b - a) * weight for a, b in zip(
                            self.points[right - 1].positions, self.points[right].positions)]
                    else:
                        values = self.points[min(right, len(self.points) - 1)].positions
                    self.positions.update(zip(trajectory.joint_names, values))
                    break
                self.positions.update(zip(trajectory.joint_names, self.points[-1].positions))
                self.started += self.duration
                self.points = None
            self.apply_scene(segment.scene_diff)
            self.index += 1
        if self.index == len(self.segments) and self.finished is None:
            self.finished = now
        state = JointState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.name = [joint for joint in self.positions if joint not in MIMIC_JOINTS]
        state.position = [self.positions[joint] for joint in state.name]
        self.joints.publish(state)


def main():
    rclpy.init()
    node = Playback()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
