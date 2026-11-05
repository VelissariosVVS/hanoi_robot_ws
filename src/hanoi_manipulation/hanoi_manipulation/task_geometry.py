import math

import numpy as np


# =========================================================
# Reference frame
# =========================================================

BASE_FRAME = "base"
TOOL_FRAME = "tool0"


# =========================================================
# Physical Hanoi geometry
# =========================================================

# Raised puzzle configuration.
#
# Original table top:
#   -0.025 m
#
# Current simulation table top:
#   +0.025 m
#
TABLE_TOP_Z = 0.025

PEG_X = 0.250

PEG_Y = {
    "peg_1": -0.150,
    "peg_2": 0.000,
    "peg_3": 0.150,
}

PEG_HEIGHT = 0.200

DISK_HEIGHT = 0.020

DISK_OUTER_RADIUS = {
    "disk_1": 0.060,
    "disk_2": 0.050,
    "disk_3": 0.040,
}

DISK_INNER_RADIUS = 0.020


# =========================================================
# Homogeneous transformation helpers
# =========================================================

def translation_matrix(x, y, z):
    """
    Create a 4x4 homogeneous transformation containing
    only translation.
    """

    T = np.eye(
        4,
        dtype=float,
    )

    T[0, 3] = x
    T[1, 3] = y
    T[2, 3] = z

    return T


def rotation_x(angle):
    """
    4x4 homogeneous rotation about the X axis.
    """

    c = math.cos(angle)
    s = math.sin(angle)

    return np.array(
        [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, c, -s, 0.0],
            [0.0, s, c, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def rotation_y(angle):
    """
    4x4 homogeneous rotation about the Y axis.
    """

    c = math.cos(angle)
    s = math.sin(angle)

    return np.array(
        [
            [c, 0.0, s, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-s, 0.0, c, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def rotation_z(angle):
    """
    4x4 homogeneous rotation about the Z axis.
    """

    c = math.cos(angle)
    s = math.sin(angle)

    return np.array(
        [
            [c, -s, 0.0, 0.0],
            [s, c, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def compose(*transforms):
    """
    Compose homogeneous transformations from left to right.

    Example:

        T_base_grasp = compose(
            T_base_disk,
            T_disk_grasp,
        )
    """

    result = np.eye(
        4,
        dtype=float,
    )

    for transform in transforms:
        result = (
            result
            @ transform
        )

    return result


def inverse_transform(T):
    """
    Compute the inverse of a rigid-body homogeneous transform.
    """

    R = T[:3, :3]
    p = T[:3, 3]

    T_inv = np.eye(
        4,
        dtype=float,
    )

    T_inv[:3, :3] = R.T

    T_inv[:3, 3] = (
        -R.T
        @ p
    )

    return T_inv


# =========================================================
# Peg frames
# =========================================================

def get_peg_transform(
    peg_name,
):
    """
    Return:

        ^base T_peg

    Peg frame origin:

        centre of the peg axis at the top surface
        of the table.

    +Z:

        upward along the peg.

    +X and +Y:

        aligned with the base frame.
    """

    if peg_name not in PEG_Y:

        raise ValueError(
            f"Unknown peg: {peg_name}"
        )

    return translation_matrix(
        PEG_X,
        PEG_Y[peg_name],
        TABLE_TOP_Z,
    )


# =========================================================
# Disk stack geometry
# =========================================================

def disk_local_center_z(
    level,
):
    """
    Disk centre height relative to the table surface.

    level 0:
        first disk on table.

    level 1:
        second disk.

    level 2:
        third disk.
    """

    if level < 0:

        raise ValueError(
            "Disk stack level cannot be negative."
        )

    return (
        DISK_HEIGHT / 2.0
        + level * DISK_HEIGHT
    )


def get_disk_transform(
    disk_name,
    peg_name,
    level,
):
    """
    Return:

        ^base T_disk

    The disk frame is located at the geometric centre
    of the disk.
    """

    if disk_name not in (
        DISK_OUTER_RADIUS
    ):

        raise ValueError(
            f"Unknown disk: {disk_name}"
        )

    T_base_peg = (
        get_peg_transform(
            peg_name
        )
    )

    T_peg_disk = (
        translation_matrix(
            0.0,
            0.0,
            disk_local_center_z(
                level
            ),
        )
    )

    return compose(
        T_base_peg,
        T_peg_disk,
    )


# =========================================================
# Initial Hanoi state
# =========================================================

INITIAL_HANOI_STATE = {
    "peg_1": [
        "disk_1",
        "disk_2",
        "disk_3",
    ],
    "peg_2": [],
    "peg_3": [],
}


def get_initial_disk_transforms():
    """
    Compute full SE(3) pose of every disk in the
    initial Towers of Hanoi configuration.
    """

    disk_transforms = {}

    for (
        peg_name,
        disks,
    ) in INITIAL_HANOI_STATE.items():

        for (
            level,
            disk_name,
        ) in enumerate(
            disks
        ):

            disk_transforms[
                disk_name
            ] = (
                get_disk_transform(
                    disk_name=disk_name,
                    peg_name=peg_name,
                    level=level,
                )
            )

    return disk_transforms


# =========================================================
# Utility functions
# =========================================================

def position_from_transform(T):
    """
    Extract [x, y, z] from a homogeneous transform.
    """

    return T[
        :3,
        3,
    ].copy()


def rotation_from_transform(T):
    """
    Extract the 3x3 rotation matrix.
    """

    return T[
        :3,
        :3,
    ].copy()


def print_transform(
    name,
    T,
):
    """
    Pretty-print a homogeneous transform.
    """

    np.set_printoptions(
        precision=4,
        suppress=True,
    )

    print()
    print(name)
    print(
        "-" * len(name)
    )

    print(T)

    position = (
        position_from_transform(
            T
        )
    )

    print(
        "position = "
        f"({position[0]:.4f}, "
        f"{position[1]:.4f}, "
        f"{position[2]:.4f})"
    )


# =========================================================
# Geometry validation
# =========================================================

def validate_geometry():
    """
    Perform basic consistency checks on the current
    Hanoi geometry.
    """

    peg_y_values = list(
        PEG_Y.values()
    )

    if len(
        set(
            peg_y_values
        )
    ) != len(
        peg_y_values
    ):

        raise ValueError(
            "Peg Y positions are not unique."
        )

    if not (
        DISK_OUTER_RADIUS[
            "disk_1"
        ]
        >
        DISK_OUTER_RADIUS[
            "disk_2"
        ]
        >
        DISK_OUTER_RADIUS[
            "disk_3"
        ]
    ):

        raise ValueError(
            "Disk radii do not follow "
            "disk_1 > disk_2 > disk_3."
        )

    for (
        disk_name,
        radius,
    ) in (
        DISK_OUTER_RADIUS.items()
    ):

        if (
            DISK_INNER_RADIUS
            >= radius
        ):

            raise ValueError(
                f"Invalid geometry for "
                f"{disk_name}: inner radius "
                "must be smaller than outer radius."
            )

    print(
        "Geometry validation passed."
    )


# =========================================================
# Standalone test
# =========================================================

def main():

    validate_geometry()

    print()
    print(
        "========================================"
    )

    print(
        "HANOI FULL-POSE GEOMETRY TEST"
    )

    print(
        "========================================"
    )

    for peg_name in [
        "peg_1",
        "peg_2",
        "peg_3",
    ]:

        T_base_peg = (
            get_peg_transform(
                peg_name
            )
        )

        print_transform(
            f"T_base_{peg_name}",
            T_base_peg,
        )

    disk_transforms = (
        get_initial_disk_transforms()
    )

    for disk_name in [
        "disk_1",
        "disk_2",
        "disk_3",
    ]:

        print_transform(
            f"T_base_{disk_name}",
            disk_transforms[
                disk_name
            ],
        )

    print()

    print(
        "Expected initial disk centres:"
    )

    print(
        "disk_1: "
        "(0.2500, -0.1500, 0.0350)"
    )

    print(
        "disk_2: "
        "(0.2500, -0.1500, 0.0550)"
    )

    print(
        "disk_3: "
        "(0.2500, -0.1500, 0.0750)"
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
