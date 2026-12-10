#!/usr/bin/env python3
"""Load the static Gazebo Hanoi world into MoveIt's planning scene."""

from pathlib import Path
import struct
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Pose

from moveit_msgs.msg import (
    AllowedCollisionEntry,
    CollisionObject,
    ObjectColor,
    PlanningScene,
    PlanningSceneComponents
)

from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene

import rclpy
from rclpy.node import Node

from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive


# ============================================================
# 1. SDF POSE CONVERSION
# ============================================================

def translation(element):
    """Convert an SDF translation into a ROS Pose message."""

    pose = Pose()

    # Identity quaternion: no rotation.
    pose.orientation.w = 1.0

    # If no pose is specified, use the origin of the parent frame.
    if element is None:
        return pose

    # Arbitrary reference-frame transformations are not supported.
    if element.attrib.get('relative_to'):
        raise ValueError(
            'The scene loader requires poses in their parent frame'
        )

    # SDF pose format: x, y, z, roll, pitch, yaw.
    values = [float(value) for value in element.text.split()]

    # This implementation supports translations only.
    if len(values) != 6 or any(value != 0 for value in values[3:]):
        raise ValueError(
            'The measured scene uses translation-only poses'
        )

    # Assign the Cartesian position.
    pose.position.x, pose.position.y, pose.position.z = values[:3]

    return pose


# ============================================================
# 2. STL MESH LOADING
# ============================================================

def load_mesh(uri):
    """Convert a binary STL file into a ROS Mesh message."""

    # Require a ROS package resource URI.
    if not uri.startswith('package://'):
        raise ValueError('Expected a package:// mesh URI')

    # Separate the package name from the relative file path.
    package, relative = uri[len('package://'):].split('/', 1)

    # Locate the installed package and read the STL binary data.
    data = (
        Path(get_package_share_directory(package)) / relative
    ).read_bytes()

    # Read the number of triangles after the 80-byte STL header.
    count = struct.unpack_from('<I', data, 80)[0]

    # Each binary STL triangle occupies exactly 50 bytes.
    if len(data) != 84 + 50 * count:
        raise ValueError('Expected a binary STL mesh')

    # Create an empty ROS mesh.
    mesh = Mesh()

    # Process every triangle in the STL file.
    for index in range(count):

        # Read the normal vector, three vertices and attribute field.
        values = struct.unpack_from(
            '<12fH',
            data,
            84 + index * 50
        )

        # Index of the first new vertex.
        first = len(mesh.vertices)

        # Extract the three vertices.
        # Indices 0–2 contain the unused normal vector.
        for offset in (3, 6, 9):
            mesh.vertices.append(
                Point(
                    x=float(values[offset]),
                    y=float(values[offset + 1]),
                    z=float(values[offset + 2])
                )
            )

        # Connect the three vertices into a triangle.
        mesh.triangles.append(
            MeshTriangle(
                vertex_indices=[first, first + 1, first + 2]
            )
        )

    return mesh


# ============================================================
# 3. ENVIRONMENT GEOMETRY LOADING
# ============================================================

def load_objects(world_path):
    """Convert the static SDF environment into MoveIt objects."""

    # Store collision objects and visualization colors.
    objects, colors = [], []

    # Parse the SDF XML file and locate the world element.
    world = ET.parse(world_path).getroot().find('world')

    # Process every model defined in the world.
    for model in world.findall('model'):

        # Only explicitly static SDF models are supported.
        if model.findtext('static') != 'true':
            raise ValueError(
                'Only fixed environment objects belong in this scene'
            )

        # Create a MoveIt collision object.
        obj = CollisionObject()

        # Object pose is expressed relative to the world frame.
        obj.header.frame_id = 'world'

        # Use the SDF model name as the object's unique identifier.
        obj.id = model.attrib['name']

        # Add the object or replace an existing object with this ID.
        obj.operation = CollisionObject.ADD

        # Read the model pose directly from the SDF.
        obj.pose = translation(model.find('pose'))

        # Process every link belonging to this model.
        for link in model.findall('link'):

            # Link position relative to the model frame.
            link_pose = translation(link.find('pose'))

            # Process every collision geometry belonging to the link.
            for collision in link.findall('collision'):

                # Collision pose relative to the link frame.
                pose = translation(collision.find('pose'))

                # Convert the collision position into the model frame.
                # Simple addition is valid because rotations are zero.
                pose.position.x += link_pose.position.x
                pose.position.y += link_pose.position.y
                pose.position.z += link_pose.position.z

                # Extract the collision geometry.
                geometry = collision.find('geometry')

                # --------------------------------------------
                # Box geometry: table, robot platform, etc.
                # --------------------------------------------
                if geometry.find('box') is not None:

                    primitive = SolidPrimitive(
                        type=SolidPrimitive.BOX
                    )

                    # Read X, Y and Z dimensions from the SDF.
                    primitive.dimensions = [
                        float(v)
                        for v in geometry.findtext('box/size').split()
                    ]

                # --------------------------------------------
                # Cylinder geometry: Hanoi pegs.
                # --------------------------------------------
                elif geometry.find('cylinder') is not None:

                    primitive = SolidPrimitive(
                        type=SolidPrimitive.CYLINDER
                    )

                    # ROS cylinder dimensions: height, radius.
                    primitive.dimensions = [
                        float(geometry.findtext('cylinder/length')),
                        float(geometry.findtext('cylinder/radius'))
                    ]

                # --------------------------------------------
                # Mesh geometry: Hanoi rings.
                # --------------------------------------------
                elif geometry.find('mesh') is not None:

                    # Load the STL collision mesh.
                    obj.meshes.append(
                        load_mesh(geometry.findtext('mesh/uri'))
                    )

                    # Store its pose relative to the model.
                    obj.mesh_poses.append(pose)

                    # Meshes are stored separately from primitives.
                    continue

                else:
                    raise ValueError(
                        'Unsupported geometry in ' + obj.id
                    )

                # Store the box or cylinder and its corresponding pose.
                obj.primitives.append(primitive)
                obj.primitive_poses.append(pose)

        # Read the object's visualization color from the SDF.
        rgba = [
            float(v)
            for v in model.findtext(
                'link/visual/material/diffuse'
            ).split()
        ]

        # Associate the color with the collision object's ID.
        color = ObjectColor(id=obj.id)

        color.color.r = rgba[0]
        color.color.g = rgba[1]
        color.color.b = rgba[2]
        color.color.a = rgba[3]

        # Store the completed collision object and color.
        objects.append(obj)
        colors.append(color)

    return objects, colors


# ============================================================
# 4. ALLOWED COLLISION MATRIX
# ============================================================

def allow_mount_contact(matrix):
    """Preserve existing collision permissions and allow mounting contact."""

    # Ensure that the base and mounting platform exist in the ACM.
    for name in ('base', 'robot_platform'):

        if name not in matrix.entry_names:

            matrix.entry_names.append(name)

            # Add a new column to every existing row.
            for row in matrix.entry_values:
                row.enabled.append(False)

            # Add a new row to the collision matrix.
            matrix.entry_values.append(
                AllowedCollisionEntry(
                    enabled=[False] * len(matrix.entry_names)
                )
            )

    # Find the corresponding matrix indices.
    base = matrix.entry_names.index('base')
    platform = matrix.entry_names.index('robot_platform')

    # Permit intentional base/platform contact in both directions.
    matrix.entry_values[base].enabled[platform] = True
    matrix.entry_values[platform].enabled[base] = True

    return matrix


# ============================================================
# 5. ROS 2 SERVICE COMMUNICATION
# ============================================================

def call_service(node, client, request):
    """Send a ROS service request and return its response."""

    # Wait approximately 60 seconds for the service to become available.
    for attempt in range(60):

        if client.wait_for_service(timeout_sec=1.0):
            break

        # Print a waiting message approximately every ten seconds.
        if attempt % 10 == 0:
            node.get_logger().info(
                'Waiting for ' + client.srv_name
            )

    else:
        raise RuntimeError(
            'Service unavailable: ' + client.srv_name
        )

    # Send the service request asynchronously.
    future = client.call_async(request)

    # Process callbacks until the response arrives or the timeout expires.
    rclpy.spin_until_future_complete(
        node,
        future,
        timeout_sec=30.0
    )

    # Verify that a response was received.
    if not future.done() or future.result() is None:
        raise RuntimeError(
            'Service call failed: ' + client.srv_name
        )

    return future.result()


# ============================================================
# 6. MAIN FUNCTION
# ============================================================

def main():

    # Initialize ROS 2 and create the scene loader node.
    rclpy.init()
    node = Node('hanoi_scene')

    try:
        empty_board = node.declare_parameter('empty_board', False).value
        board_removed = node.declare_parameter('board_removed', False).value

        # Locate the installed MoveIt configuration package.
        share = Path(
            get_package_share_directory('hanoi_moveit_config')
        )

        # The SDF is the source of all environment geometry and poses.
        world_path = share / 'config/hanoi_world.sdf'

        # Construct collision objects exactly as defined in the SDF.
        objects, colors = load_objects(world_path)
        platform_height = node.declare_parameter('robot_platform_height', 0.0).value
        if platform_height:
            if not 0.0 < platform_height < float('inf'):
                raise ValueError('Robot platform height must be finite and positive')
            platform = next(obj for obj in objects if obj.id == 'robot_platform')
            platform.pose.position.z = platform_height / 2.0
            platform.primitives[0].dimensions[SolidPrimitive.BOX_Z] = platform_height

        ring_ids = {'ring_small', 'ring_medium', 'ring_large'}
        if board_removed:
            objects = [obj for obj in objects if obj.id == 'robot_platform']
        elif empty_board:
            objects = [obj for obj in objects if obj.id not in ring_ids]
            colors = [color for color in colors if color.id not in ring_ids]

        # Store the IDs of the objects this workflow should load.
        desired_ids = {obj.id for obj in objects}

        # Known Hanoi objects managed by this scene loader.
        # This prevents removing unrelated MoveIt obstacles.
        managed_ids = {
            'hanoi_table',
            'robot_platform',
            'peg_left',
            'peg_middle',
            'peg_right',
        } | ring_ids

        # Create a client to retrieve the current planning scene.
        getter = node.create_client(
            GetPlanningScene,
            '/get_planning_scene'
        )

        request = GetPlanningScene.Request()

        # Request the current collision matrix and world geometry.
        request.components.components = (
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX |
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        )

        # Retrieve the current MoveIt planning scene.
        current = call_service(node, getter, request).scene

        # Identify objects that currently exist in MoveIt.
        existing_ids = {
            obj.id for obj in current.world.collision_objects
        }

        # Find previously loaded Hanoi objects that are no longer
        # defined in the SDF.
        removed_ids = (
            (existing_ids & managed_ids) - desired_ids
        )

        # Explicitly remove these objects from MoveIt.
        for object_id in removed_ids:

            obj = CollisionObject()

            obj.header.frame_id = 'world'
            obj.id = object_id
            obj.operation = CollisionObject.REMOVE

            objects.append(obj)

        # Construct the planning scene update.
        scene = PlanningScene()

        # Modify the existing scene instead of replacing it.
        scene.is_diff = True

        # Preserve the existing robot state.
        scene.robot_state.is_diff = True

        # Include the new, updated and removed collision objects.
        scene.world.collision_objects = objects

        # Include object visualization colors.
        scene.object_colors = colors

        # Preserve existing ACM permissions and allow mounting contact.
        scene.allowed_collision_matrix = allow_mount_contact(
            current.allowed_collision_matrix
        )

        # Create a client for applying planning scene updates.
        apply = node.create_client(
            ApplyPlanningScene,
            '/apply_planning_scene'
        )

        # Send the updated scene to MoveIt.
        result = call_service(
            node,
            apply,
            ApplyPlanningScene.Request(scene=scene)
        )

        # Verify that MoveIt accepted the update.
        if not result.success:
            raise RuntimeError(
                'MoveIt rejected the Hanoi planning scene'
            )

        # Retrieve the world geometry again for verification.
        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        )

        actual = call_service(
            node,
            getter,
            request
        ).scene.world.collision_objects

        # Identify all objects currently present in MoveIt.
        actual_ids = {obj.id for obj in actual}

        # Verify that every SDF object exists in the planning scene.
        if not desired_ids.issubset(actual_ids):
            raise RuntimeError(
                'Some Hanoi objects are missing after applying the scene'
            )

        # Verify that the objects removed from the SDF are also
        # absent from MoveIt.
        if removed_ids.intersection(actual_ids):
            raise RuntimeError(
                'Removed Hanoi objects remain in the planning scene'
            )

        # Report successful scene initialization.
        node.get_logger().info(
            f'Hanoi scene ready: {len(desired_ids)} objects loaded.'
        )

    except Exception as error:

        # Report and propagate any error.
        node.get_logger().error(str(error))
        raise

    finally:

        # Release ROS resources even if an error occurs.
        node.destroy_node()
        rclpy.shutdown()


# Execute main only when the script is run directly.
if __name__ == '__main__':
    main()
