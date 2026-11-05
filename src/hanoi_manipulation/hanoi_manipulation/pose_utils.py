import math

import numpy as np

from geometry_msgs.msg import Pose


# =========================================================
# Rotation matrix -> quaternion
# =========================================================

def rotation_matrix_to_quaternion(R):
    """
    Convert a 3x3 rotation matrix to a quaternion.

    Returns:

        qx, qy, qz, qw

    The implementation assumes that R represents
    a proper rotation matrix.
    """

    if R.shape != (3, 3):
        raise ValueError(
            "Rotation matrix must have shape (3, 3)."
        )

    trace = (
        R[0, 0]
        + R[1, 1]
        + R[2, 2]
    )

    if trace > 0.0:

        s = math.sqrt(
            trace + 1.0
        ) * 2.0

        qw = 0.25 * s

        qx = (
            R[2, 1]
            - R[1, 2]
        ) / s

        qy = (
            R[0, 2]
            - R[2, 0]
        ) / s

        qz = (
            R[1, 0]
            - R[0, 1]
        ) / s

    elif (
        R[0, 0] > R[1, 1]
        and
        R[0, 0] > R[2, 2]
    ):

        s = math.sqrt(
            1.0
            + R[0, 0]
            - R[1, 1]
            - R[2, 2]
        ) * 2.0

        qw = (
            R[2, 1]
            - R[1, 2]
        ) / s

        qx = 0.25 * s

        qy = (
            R[0, 1]
            + R[1, 0]
        ) / s

        qz = (
            R[0, 2]
            + R[2, 0]
        ) / s

    elif R[1, 1] > R[2, 2]:

        s = math.sqrt(
            1.0
            + R[1, 1]
            - R[0, 0]
            - R[2, 2]
        ) * 2.0

        qw = (
            R[0, 2]
            - R[2, 0]
        ) / s

        qx = (
            R[0, 1]
            + R[1, 0]
        ) / s

        qy = 0.25 * s

        qz = (
            R[1, 2]
            + R[2, 1]
        ) / s

    else:

        s = math.sqrt(
            1.0
            + R[2, 2]
            - R[0, 0]
            - R[1, 1]
        ) * 2.0

        qw = (
            R[1, 0]
            - R[0, 1]
        ) / s

        qx = (
            R[0, 2]
            + R[2, 0]
        ) / s

        qy = (
            R[1, 2]
            + R[2, 1]
        ) / s

        qz = 0.25 * s

    quaternion = np.array(
        [
            qx,
            qy,
            qz,
            qw,
        ],
        dtype=float,
    )

    norm = np.linalg.norm(
        quaternion
    )

    if norm == 0.0:
        raise ValueError(
            "Quaternion norm is zero."
        )

    quaternion /= norm

    return quaternion


# =========================================================
# Homogeneous matrix -> geometry_msgs/Pose
# =========================================================

def transform_to_pose(T):
    """
    Convert a 4x4 homogeneous transformation matrix
    into geometry_msgs/Pose.

    Input:

        T =
        [ R  p ]
        [ 0  1 ]

    Output:

        geometry_msgs.msg.Pose
    """

    if T.shape != (4, 4):
        raise ValueError(
            "Transformation matrix must have shape (4, 4)."
        )

    pose = Pose()

    # -----------------------------------------------------
    # Translation
    # -----------------------------------------------------

    pose.position.x = float(
        T[0, 3]
    )

    pose.position.y = float(
        T[1, 3]
    )

    pose.position.z = float(
        T[2, 3]
    )

    # -----------------------------------------------------
    # Orientation
    # -----------------------------------------------------

    R = T[:3, :3]

    qx, qy, qz, qw = (
        rotation_matrix_to_quaternion(
            R
        )
    )

    pose.orientation.x = float(qx)
    pose.orientation.y = float(qy)
    pose.orientation.z = float(qz)
    pose.orientation.w = float(qw)

    return pose


# =========================================================
# Standalone test
# =========================================================

def main():

    T = np.eye(
        4,
        dtype=float,
    )

    T[0, 3] = 0.200
    T[1, 3] = -0.150
    T[2, 3] = 0.025

    pose = transform_to_pose(
        T
    )

    print()
    print(
        "========================================"
    )
    print(
        "TRANSFORM -> ROS POSE TEST"
    )
    print(
        "========================================"
    )

    print(
        "Position:"
    )

    print(
        f"x = {pose.position.x:.4f}"
    )

    print(
        f"y = {pose.position.y:.4f}"
    )

    print(
        f"z = {pose.position.z:.4f}"
    )

    print()
    print(
        "Quaternion:"
    )

    print(
        f"x = {pose.orientation.x:.4f}"
    )

    print(
        f"y = {pose.orientation.y:.4f}"
    )

    print(
        f"z = {pose.orientation.z:.4f}"
    )

    print(
        f"w = {pose.orientation.w:.4f}"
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
