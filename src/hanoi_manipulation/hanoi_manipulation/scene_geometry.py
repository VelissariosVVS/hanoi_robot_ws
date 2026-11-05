import math

from geometry_msgs.msg import Pose, Point
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive, Mesh, MeshTriangle


# =========================================================
# Reference frame
# =========================================================

FRAME_ID = "base"


# =========================================================
# Table geometry
# =========================================================

TABLE_SIZE_X = 0.60
TABLE_SIZE_Y = 0.60
TABLE_SIZE_Z = 0.05

TABLE_CENTER_X = 0.0
TABLE_CENTER_Y = 0.0

# Raised by 0.050 m compared with the original setup.
#
# Original:
#   center = -0.050
#   top    = -0.025
#
# Current:
#   center =  0.000
#   top    =  0.025
#
TABLE_CENTER_Z = 0.000

TABLE_TOP_Z = (
    TABLE_CENTER_Z
    + TABLE_SIZE_Z / 2.0
)


# =========================================================
# Peg geometry
# =========================================================

PEG_HEIGHT = 0.20
PEG_RADIUS = 0.015

PEG_X = 0.25

PEG_Y_VALUES = {
    "peg_1": -0.15,
    "peg_2": 0.00,
    "peg_3": 0.15,
}

PEG_CENTER_Z = (
    TABLE_TOP_Z
    + PEG_HEIGHT / 2.0
)

PEG_TOP_Z = (
    TABLE_TOP_Z
    + PEG_HEIGHT
)


# =========================================================
# Disk geometry
# =========================================================

DISK_HEIGHT = 0.020
COLLISION_DISK_HEIGHT = 0.018
DISK_INNER_RADIUS = 0.020

DISK_RADII = {
    "disk_1": 0.060,
    "disk_2": 0.050,
    "disk_3": 0.040,
}

MESH_SEGMENTS = 64


# =========================================================
# Helper: disk centre height
# =========================================================

def disk_center_z(level):

    return (
        TABLE_TOP_Z
        + DISK_HEIGHT / 2.0
        + level * DISK_HEIGHT
    )


# =========================================================
# Ring mesh
# =========================================================

def create_ring_mesh(
    outer_radius,
    inner_radius,
    height,
    segments=MESH_SEGMENTS,
):

    mesh = Mesh()

    half_height = height / 2.0

    for i in range(segments):

        angle = (
            2.0
            * math.pi
            * i
            / segments
        )

        cos_a = math.cos(angle)
        sin_a = math.sin(angle)

        mesh.vertices.append(
            Point(
                x=outer_radius * cos_a,
                y=outer_radius * sin_a,
                z=-half_height,
            )
        )

        mesh.vertices.append(
            Point(
                x=outer_radius * cos_a,
                y=outer_radius * sin_a,
                z=half_height,
            )
        )

        mesh.vertices.append(
            Point(
                x=inner_radius * cos_a,
                y=inner_radius * sin_a,
                z=-half_height,
            )
        )

        mesh.vertices.append(
            Point(
                x=inner_radius * cos_a,
                y=inner_radius * sin_a,
                z=half_height,
            )
        )

    def add_triangle(a, b, c):

        triangle = MeshTriangle()

        triangle.vertex_indices = [
            a,
            b,
            c,
        ]

        mesh.triangles.append(
            triangle
        )

    for i in range(segments):

        current = i
        nxt = (
            i + 1
        ) % segments

        co_b = current * 4 + 0
        co_t = current * 4 + 1
        ci_b = current * 4 + 2
        ci_t = current * 4 + 3

        no_b = nxt * 4 + 0
        no_t = nxt * 4 + 1
        ni_b = nxt * 4 + 2
        ni_t = nxt * 4 + 3

        add_triangle(
            co_b,
            no_b,
            no_t,
        )

        add_triangle(
            co_b,
            no_t,
            co_t,
        )

        add_triangle(
            ci_b,
            ni_t,
            ni_b,
        )

        add_triangle(
            ci_b,
            ci_t,
            ni_t,
        )

        add_triangle(
            co_t,
            no_t,
            ni_t,
        )

        add_triangle(
            co_t,
            ni_t,
            ci_t,
        )

        add_triangle(
            co_b,
            ni_b,
            no_b,
        )

        add_triangle(
            co_b,
            ci_b,
            ni_b,
        )

    return mesh


# =========================================================
# Table CollisionObject
# =========================================================

def create_table_object():

    collision_object = (
        CollisionObject()
    )

    collision_object.header.frame_id = (
        FRAME_ID
    )

    collision_object.id = "table"

    box = SolidPrimitive()

    box.type = SolidPrimitive.BOX

    box.dimensions = [
        TABLE_SIZE_X,
        TABLE_SIZE_Y,
        TABLE_SIZE_Z,
    ]

    pose = Pose()

    pose.position.x = TABLE_CENTER_X
    pose.position.y = TABLE_CENTER_Y
    pose.position.z = TABLE_CENTER_Z

    pose.orientation.w = 1.0

    collision_object.primitives.append(
        box
    )

    collision_object.primitive_poses.append(
        pose
    )

    collision_object.operation = (
        CollisionObject.ADD
    )

    return collision_object


# =========================================================
# Peg CollisionObject
# =========================================================

def create_peg_object(
    peg_name,
):

    collision_object = (
        CollisionObject()
    )

    collision_object.header.frame_id = (
        FRAME_ID
    )

    collision_object.id = peg_name

    cylinder = SolidPrimitive()

    cylinder.type = (
        SolidPrimitive.CYLINDER
    )

    cylinder.dimensions = [
        PEG_HEIGHT,
        PEG_RADIUS,
    ]

    pose = Pose()

    pose.position.x = PEG_X

    pose.position.y = (
        PEG_Y_VALUES[peg_name]
    )

    pose.position.z = PEG_CENTER_Z

    pose.orientation.w = 1.0

    collision_object.primitives.append(
        cylinder
    )

    collision_object.primitive_poses.append(
        pose
    )

    collision_object.operation = (
        CollisionObject.ADD
    )

    return collision_object


# =========================================================
# Disk CollisionObject
# =========================================================

def create_disk_object(
    disk_name,
    peg_name,
    level,
):

    collision_object = (
        CollisionObject()
    )

    collision_object.header.frame_id = (
        FRAME_ID
    )

    collision_object.id = disk_name

    mesh = create_ring_mesh(
        outer_radius=DISK_RADII[
            disk_name
        ],
        inner_radius=DISK_INNER_RADIUS,
        height=COLLISION_DISK_HEIGHT,
    )

    pose = Pose()

    pose.position.x = PEG_X

    pose.position.y = (
        PEG_Y_VALUES[peg_name]
    )

    pose.position.z = (
        disk_center_z(level)
    )

    pose.orientation.w = 1.0

    collision_object.meshes.append(
        mesh
    )

    collision_object.mesh_poses.append(
        pose
    )

    collision_object.operation = (
        CollisionObject.ADD
    )

    return collision_object


# =========================================================
# Complete initial Hanoi environment
# =========================================================

def create_initial_environment():

    objects = []

    objects.append(
        create_table_object()
    )

    for peg_name in [
        "peg_1",
        "peg_2",
        "peg_3",
    ]:

        objects.append(
            create_peg_object(
                peg_name
            )
        )

    initial_disks = [
        "disk_1",
        "disk_2",
        "disk_3",
    ]

    for level, disk_name in enumerate(
        initial_disks
    ):

        objects.append(
            create_disk_object(
                disk_name=disk_name,
                peg_name="peg_1",
                level=level,
            )
        )

    return objects
