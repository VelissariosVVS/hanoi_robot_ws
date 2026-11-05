import math

import numpy as np

from hanoi_manipulation.task_geometry import (
    DISK_OUTER_RADIUS,
    compose,
    translation_matrix,
    rotation_y,
    rotation_z,
)


# =========================================================
# Grasp design parameters
# =========================================================

# tool0 represents the suction contact point.
#
# Therefore, for an ideal side grasp, tool0 is placed
# directly on the outer cylindrical surface of the disk.
#
# A zero value means geometrical contact.
SIDE_CLEARANCE = 0.0

# Distance from the grasp/contact point to the pregrasp pose.
PREGRASP_DISTANCE = 0.050

# Distance used after release to move away from the disk.
RETREAT_DISTANCE = 0.050

# Vertical clearance motion after the disk has been attached.
LIFT_DISTANCE = 0.120


# =========================================================
# Tool orientation
# =========================================================

def get_side_grasp_rotation(
    suction_roll=0.0,
):
    """
    Return the side-suction orientation of tool0.

    Current URDF convention:

        tool0 local +Z

    is the suction axis.

    For a disk approached from its negative-X side,
    the suction axis must point toward base-frame +X.

    Ry(+90 deg) maps:

        tool local +Z -> base +X

    suction_roll represents an additional rotation around
    the tool's own suction axis.

    This rotational degree of freedom is useful because
    rotating around the suction axis does not change the
    direction in which the suction cup contacts the disk.

    Rotation convention:

        R = Ry(+90 deg) Rz(suction_roll)

    The second rotation is therefore around the tool-local
    Z axis before it is mapped into the base frame.
    """

    return compose(
        rotation_y(
            math.pi / 2.0
        ),
        rotation_z(
            suction_roll
        ),
    )


# =========================================================
# Relative disk -> tool transforms
# =========================================================

def get_disk_to_grasp_transform(
    disk_name,
    suction_roll=0.0,
):
    """
    Return:

        ^disk T_tool_grasp

    tool0 is positioned directly on the negative-X
    outer surface of the disk.

    Since tool0 is the suction contact point:

        x = -disk_radius

    plus any explicitly configured SIDE_CLEARANCE.
    """

    if disk_name not in DISK_OUTER_RADIUS:
        raise ValueError(
            f"Unknown disk: {disk_name}"
        )

    radius = DISK_OUTER_RADIUS[
        disk_name
    ]

    T_translation = translation_matrix(
        -(
            radius
            + SIDE_CLEARANCE
        ),
        0.0,
        0.0,
    )

    T_rotation = get_side_grasp_rotation(
        suction_roll
    )

    return compose(
        T_translation,
        T_rotation,
    )


def get_disk_to_pregrasp_transform(
    disk_name,
    suction_roll=0.0,
):
    """
    Return:

        ^disk T_tool_pregrasp

    The pregrasp is farther away from the disk along
    the negative-X direction.

    The tool orientation is identical to the grasp
    orientation.

    PREGRASP -> GRASP will later be implemented as a
    Cartesian linear approach toward +X.
    """

    if disk_name not in DISK_OUTER_RADIUS:
        raise ValueError(
            f"Unknown disk: {disk_name}"
        )

    radius = DISK_OUTER_RADIUS[
        disk_name
    ]

    T_translation = translation_matrix(
        -(
            radius
            + SIDE_CLEARANCE
            + PREGRASP_DISTANCE
        ),
        0.0,
        0.0,
    )

    T_rotation = get_side_grasp_rotation(
        suction_roll
    )

    return compose(
        T_translation,
        T_rotation,
    )


def get_disk_to_retreat_transform(
    disk_name,
    suction_roll=0.0,
):
    """
    Return:

        ^disk T_tool_retreat

    After releasing a disk, the tool moves away from
    the disk along the negative-X direction.
    """

    if disk_name not in DISK_OUTER_RADIUS:
        raise ValueError(
            f"Unknown disk: {disk_name}"
        )

    radius = DISK_OUTER_RADIUS[
        disk_name
    ]

    T_translation = translation_matrix(
        -(
            radius
            + SIDE_CLEARANCE
            + RETREAT_DISTANCE
        ),
        0.0,
        0.0,
    )

    T_rotation = get_side_grasp_rotation(
        suction_roll
    )

    return compose(
        T_translation,
        T_rotation,
    )


def get_disk_to_lift_transform(
    disk_name,
    suction_roll=0.0,
):
    """
    Return:

        ^disk T_tool_lift

    The disk has already been attached.

    Unlike the old implementation, lift does NOT first
    move the tool away horizontally.

    It keeps the side-contact X coordinate and raises
    the attached disk vertically along base-frame +Z.

    This is required to clear the source peg before
    free-space transfer planning.
    """

    if disk_name not in DISK_OUTER_RADIUS:
        raise ValueError(
            f"Unknown disk: {disk_name}"
        )

    radius = DISK_OUTER_RADIUS[
        disk_name
    ]

    T_translation = translation_matrix(
        -(
            radius
            + SIDE_CLEARANCE
        ),
        0.0,
        LIFT_DISTANCE,
    )

    T_rotation = get_side_grasp_rotation(
        suction_roll
    )

    return compose(
        T_translation,
        T_rotation,
    )


# =========================================================
# Base-frame task poses
# =========================================================

def get_grasp_pose(
    T_base_disk,
    disk_name,
    suction_roll=0.0,
):
    """
    Compute:

        ^base T_tool_grasp
            =
        ^base T_disk
        ^disk T_tool_grasp
    """

    return compose(
        T_base_disk,
        get_disk_to_grasp_transform(
            disk_name,
            suction_roll,
        ),
    )


def get_pregrasp_pose(
    T_base_disk,
    disk_name,
    suction_roll=0.0,
):
    """
    Compute:

        ^base T_tool_pregrasp
            =
        ^base T_disk
        ^disk T_tool_pregrasp
    """

    return compose(
        T_base_disk,
        get_disk_to_pregrasp_transform(
            disk_name,
            suction_roll,
        ),
    )


def get_retreat_pose(
    T_base_disk,
    disk_name,
    suction_roll=0.0,
):
    """
    Compute:

        ^base T_tool_retreat
            =
        ^base T_disk
        ^disk T_tool_retreat
    """

    return compose(
        T_base_disk,
        get_disk_to_retreat_transform(
            disk_name,
            suction_roll,
        ),
    )


def get_lift_pose(
    T_base_disk,
    disk_name,
    suction_roll=0.0,
):
    """
    Compute:

        ^base T_tool_lift
            =
        ^base T_disk
        ^disk T_tool_lift
    """

    return compose(
        T_base_disk,
        get_disk_to_lift_transform(
            disk_name,
            suction_roll,
        ),
    )


# =========================================================
# Utility
# =========================================================

def print_pose(
    name,
    T,
):
    np.set_printoptions(
        precision=4,
        suppress=True,
    )

    print()
    print(name)
    print("-" * len(name))
    print(T)

    x = T[0, 3]
    y = T[1, 3]
    z = T[2, 3]

    print(
        "position = "
        f"({x:.4f}, "
        f"{y:.4f}, "
        f"{z:.4f})"
    )


# =========================================================
# Standalone test
# =========================================================

def main():

    from hanoi_manipulation.task_geometry import (
        get_initial_disk_transforms,
    )

    disk_transforms = (
        get_initial_disk_transforms()
    )

    disk_name = "disk_3"

    T_base_disk = disk_transforms[
        disk_name
    ]

    suction_roll = 0.0

    T_pregrasp = get_pregrasp_pose(
        T_base_disk,
        disk_name,
        suction_roll,
    )

    T_grasp = get_grasp_pose(
        T_base_disk,
        disk_name,
        suction_roll,
    )

    T_retreat = get_retreat_pose(
        T_base_disk,
        disk_name,
        suction_roll,
    )

    T_lift = get_lift_pose(
        T_base_disk,
        disk_name,
        suction_roll,
    )

    print()
    print(
        "========================================"
    )
    print(
        "CURRENT SUCTION GRASP GEOMETRY TEST"
    )
    print(
        "========================================"
    )

    print_pose(
        "T_base_pregrasp",
        T_pregrasp,
    )

    print_pose(
        "T_base_grasp",
        T_grasp,
    )

    print_pose(
        "T_base_retreat",
        T_retreat,
    )

    print_pose(
        "T_base_lift",
        T_lift,
    )

    print()
    print(
        "Current side-suction convention:"
    )

    print(
        "tool local +Z -> base +X"
    )

    print(
        "suction-axis roll = "
        f"{math.degrees(suction_roll):.1f} deg"
    )

    print()
    print(
        "Expected disk_3 positions "
        "for current TABLE_TOP_Z = 0.025 m:"
    )

    print(
        "PREGRASP = "
        "(0.1600, -0.1500, 0.0750)"
    )

    print(
        "GRASP    = "
        "(0.2100, -0.1500, 0.0750)"
    )

    print(
        "LIFT     = "
        "(0.2100, -0.1500, 0.1950)"
    )

    print()
    print(
        "========================================"
    )
    print(
        "TEST COMPLETE"
    )
    print(
        "========================================"
    )


if __name__ == "__main__":
    main()
