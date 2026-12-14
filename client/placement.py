"""The set-pose tool's geometry: where a scan would be if the sensor were at a candidate pose.

The server draws the scan in the map frame at the pose it shows (the prior while Initializing, the estimate while
Tracking, the frozen pose while waiting). The pose stream gives that pose. To preview a candidate, undo the prior and
apply the candidate: `p' = C * P^-1 * p`.

The candidate is what `SetPose` asks for: a position `(x, y)` and a heading. Roll and pitch come from the
accelerometer on the server, so the candidate keeps the prior's tilt; z is the prior's z (the request leaves z out,
so the server keeps the current one). Heading is the direction of the sensor's x axis in the map's horizontal plane,
`atan2(R[1, 0], R[0, 0])`, the config's definition.

Pure numpy, no viser. Transforms are `(wxyz, position)` pairs as in `follow.py`.
"""

import math

import numpy as np

from follow import Transform, apply, inverse

TWO_PI = 2.0 * math.pi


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


def heading_of(rotation: np.ndarray) -> float | None:
    """The heading of a rotation matrix (the horizontal direction of its x axis), or None when x is (nearly)
    vertical."""
    if math.hypot(rotation[0, 0], rotation[1, 0]) < 1e-3:
        return None
    return math.atan2(rotation[1, 0], rotation[0, 0])


def rotation_about_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def candidate_rotation(prior_rotation: np.ndarray, heading: float) -> np.ndarray:
    """The prior's tilt with the heading changed to `heading`: `Rz(heading - heading(prior)) * prior`, whose
    heading is exactly `heading`. A prior whose x axis is vertical has no heading: the candidate is level."""
    current = heading_of(prior_rotation)
    if current is None:
        return rotation_about_z(heading)
    return rotation_about_z(heading - current) @ prior_rotation


def candidate_transform(prior: Transform, x: float, y: float, heading: float) -> Transform:
    """The pose `SetPose(x, y, heading)` asks for, with the prior's tilt and z."""
    rotation = candidate_rotation(wxyz_to_matrix(prior[0]), heading)
    return matrix_to_wxyz(rotation), np.array([x, y, float(prior[1][2])])


def move_scan(points: np.ndarray, prior: Transform, candidate: Transform) -> np.ndarray:
    """`points` (N x 3, drawn at the pose `prior`) as they would be drawn at `candidate`: `C * P^-1 * p`."""
    pts = np.asarray(points, dtype=float)
    r_prior, r_cand = wxyz_to_matrix(prior[0]), wxyz_to_matrix(candidate[0])
    # Row vectors: P^-1 p = R_p^T (p - t_p) is (p - t_p) @ R_p; C q = R_c q + t_c is q @ R_c^T + t_c.
    sensor = (pts - np.asarray(prior[1], dtype=float)) @ r_prior
    return sensor @ r_cand.T + np.asarray(candidate[1], dtype=float)


def wrap_angle(angle: float) -> float:
    """`angle` in (-pi, pi]."""
    wrapped = math.fmod(angle + math.pi, TWO_PI)
    if wrapped <= 0.0:
        wrapped += TWO_PI
    return wrapped - math.pi


def degrees_to_radians(degrees: float) -> float:
    """What goes on the wire: heading and sigma in radians, from the degrees of the command line and the GUI."""
    return math.radians(degrees)


def ray_plane_point(origin: np.ndarray, direction: np.ndarray, z: float) -> np.ndarray | None:
    """Where the ray hits the horizontal plane at height `z`, or None when it is parallel to it or points away."""
    o, d = np.asarray(origin, dtype=float), np.asarray(direction, dtype=float)
    if abs(d[2]) < 1e-9:
        return None
    t = (z - o[2]) / d[2]
    if t <= 0.0:
        return None
    return o + t * d


def ray_to_map_frame(origin: np.ndarray, direction: np.ndarray, root: Transform) -> tuple[np.ndarray, np.ndarray]:
    """A click ray, given in the scene's coordinates, in the map frame: every visual sits under the `/world` frame,
    which following moves (`follow.py`), so a scene point `s` is the map point `root^-1 * s`."""
    inv = inverse(root)
    o = np.asarray(origin, dtype=float)
    d = np.asarray(direction, dtype=float)
    origin_map = apply(inv, o)
    return origin_map, apply(inv, o + d) - origin_map


def click_to_map_point(origin: np.ndarray, direction: np.ndarray, root: Transform, z: float) -> np.ndarray | None:
    """Where a click in the scene lands on the horizontal plane `z = z` of the map frame, or None."""
    origin_map, direction_map = ray_to_map_frame(origin, direction, root)
    return ray_plane_point(origin_map, direction_map, z)
