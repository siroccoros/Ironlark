"""Coordinate-frame quaternion helpers for Ironlark recording verification (ENU/FLU, (x, y, z, w))."""

import math


def quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quaternion_inverse(q):
    return (-q[0], -q[1], -q[2], q[3])


def rotate_vector(q, v):
    x, y, z, w = q
    return quaternion_multiply(quaternion_multiply(q, (*v, 0.0)), (-x, -y, -z, w))[:3]


def axis_angle_to_quaternion(rotation):
    """Webots rotation [axis x, y, z, angle] as a quaternion."""
    x, y, z, angle = rotation
    norm = math.sqrt(x * x + y * y + z * z) or 1.0
    s = math.sin(angle / 2) / norm
    return (x * s, y * s, z * s, math.cos(angle / 2))


# A camera_link (FLU, looking along +x) to its optical frame (x right, y down, z forward).
CAMERA_LINK_TO_OPTICAL = (-0.5, 0.5, -0.5, 0.5)
