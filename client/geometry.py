"""Quaternion, rotation matrix and rigid transform helpers. Pure numpy.

A quaternion is `(w, x, y, z)`; a `Transform` is `(wxyz, position)` with `p_parent = R(wxyz) p + t`.

Transforms are float64, so that the follow view does not jitter far from the origin. `euler_xyz_to_wxyz` gives float32,
the precision viser takes; callers that compose with it convert first.
"""

import math

import numpy as np

Transform = tuple[np.ndarray, np.ndarray]
"""(wxyz unit quaternion, position), float64."""

IDENTITY: Transform = (np.array([1.0, 0.0, 0.0, 0.0]), np.zeros(3))

VERTICAL_AXIS_LIMIT = 1e-3
"""An x axis whose horizontal part is shorter than this has no heading."""


def quaternion_multiply(lhs: np.ndarray, rhs: np.ndarray) -> np.ndarray:
    """`lhs * rhs`, in the precision of its operands."""
    lw, lx, ly, lz = lhs
    rw, rx, ry, rz = rhs
    return np.array(
        [
            lw * rw - lx * rx - ly * ry - lz * rz,
            lw * rx + lx * rw + ly * rz - lz * ry,
            lw * ry - lx * rz + ly * rw + lz * rx,
            lw * rz + lx * ry - ly * rx + lz * rw,
        ]
    )


def quaternion_conjugate(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def quaternion_rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """`v` rotated by the unit quaternion `q`."""
    u = q[1:]
    t = 2.0 * np.cross(u, v)
    return v + q[0] * t + np.cross(u, t)


def euler_xyz_to_wxyz(rx: float, ry: float, rz: float) -> np.ndarray:
    half_rx = rx * 0.5
    half_ry = ry * 0.5
    half_rz = rz * 0.5

    cx = np.cos(half_rx)
    sx = np.sin(half_rx)
    cy = np.cos(half_ry)
    sy = np.sin(half_ry)
    cz = np.cos(half_rz)
    sz = np.sin(half_rz)

    qx = np.array([cx, sx, 0.0, 0.0], dtype=np.float32)
    qy = np.array([cy, 0.0, sy, 0.0], dtype=np.float32)
    qz = np.array([cz, 0.0, 0.0, sz], dtype=np.float32)

    # Match the C++ transform construction order: roll * pitch * yaw.
    return quaternion_multiply(quaternion_multiply(qx, qy), qz)


def yaw_quaternion(yaw: float) -> np.ndarray:
    return np.array([math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)])


def wxyz_to_matrix(wxyz: np.ndarray) -> np.ndarray:
    """The rotation matrix of a (not necessarily unit) quaternion, w first."""
    w, x, y, z = np.asarray(wxyz, dtype=float) / np.linalg.norm(wxyz)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def matrix_to_wxyz(rotation: np.ndarray) -> np.ndarray:
    """A unit quaternion (w >= 0) of a rotation matrix."""
    m = np.asarray(rotation, dtype=float)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = np.array([0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s])
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = np.array([(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s])
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = np.array([(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s])
    else:
        s = 2.0 * math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = np.array([(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s])
    q /= np.linalg.norm(q)
    return q if q[0] >= 0.0 else -q


def rotation_about_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _heading_of_x_axis(x: float, y: float) -> float | None:
    if math.hypot(x, y) < VERTICAL_AXIS_LIMIT:
        return None
    return math.atan2(y, x)


def quaternion_heading(wxyz: np.ndarray) -> float | None:
    """Yaw of the body x axis about the world z, or None when x is (nearly) vertical. `wxyz` must be a unit
    quaternion."""
    x = quaternion_rotate(np.asarray(wxyz, float), np.array([1.0, 0.0, 0.0]))
    return _heading_of_x_axis(x[0], x[1])


def matrix_heading(rotation: np.ndarray) -> float | None:
    """`quaternion_heading` of a rotation matrix."""
    return _heading_of_x_axis(rotation[0, 0], rotation[1, 0])


def compose(a: Transform, b: Transform) -> Transform:
    """a * b."""
    q = quaternion_multiply(a[0], b[0])
    return q / np.linalg.norm(q), a[1] + quaternion_rotate(a[0], b[1])


def inverse(a: Transform) -> Transform:
    qi = quaternion_conjugate(a[0] / np.linalg.norm(a[0]))
    return qi, -quaternion_rotate(qi, a[1])


def apply(a: Transform, p: np.ndarray) -> np.ndarray:
    return a[1] + quaternion_rotate(a[0], np.asarray(p, float))
