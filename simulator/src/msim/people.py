"""People walking through a scene.

A person is six boxes (head, torso with the arms, two thighs, two shins) that follow a path on the floor. Where they
are is a function of simulated time alone (seconds since tick 0), so every LiDAR point sees them at its own time, the
camera at the frame's, and a run stays reproducible. They are not part of `Scene.boxes`: nothing collides with them,
they do not avoid the sensor, and the sensor can pass through them.

The walk: straight lines between the path's points at constant speed, and a turn on the spot at each of them. The feet
alternate: for half a stride a foot stands still on the floor, for the other half it swings forward at twice the
walking speed. The boxes stay upright (the legs are shifted, not tilted).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

HEIGHT = 1.75                    # m, the body that PARTS describes; other heights scale all of it
STRIDE = 1.2                     # m, two steps
TURN_RATE = math.radians(180.0)  # rad/s, on the spot


@dataclass(frozen=True)
class Part:
    name: str
    half: tuple[float, float, float]   # half extents: forward, left, up
    left: float                        # offset of the centre to the left, m
    up: float                          # height of the centre above the floor, m
    swing: float = 0.0                 # how much of its foot's fore-aft offset the part follows
    phase: float = 0.0                 # of that foot, in strides
    shade: float = 1.0                 # drawing only: brightness of the person's colour


PARTS = (
    Part("head", (0.10, 0.08, 0.12), 0.0, 1.63, shade=1.3),
    Part("torso", (0.12, 0.22, 0.32), 0.0, 1.19),
    Part("thigh_left", (0.08, 0.075, 0.22), 0.1, 0.65, swing=0.5, shade=0.5),
    Part("thigh_right", (0.08, 0.075, 0.22), -0.1, 0.65, swing=0.5, phase=0.5, shade=0.5),
    Part("shin_left", (0.08, 0.06, 0.215), 0.1, 0.215, swing=1.0, shade=0.5),
    Part("shin_right", (0.08, 0.06, 0.215), -0.1, 0.215, swing=1.0, phase=0.5, shade=0.5),
)


class Person:
    """One walker. `path` is walked there and back, or round and round with `loop`; at t = 0 the person is already
    `start` seconds into it."""

    def __init__(self, name: str, path, speed: float = 1.2, loop: bool = False, start: float = 0.0,
                 height: float = HEIGHT, reflectivity: float = 0.4, retro: bool = False,
                 color: tuple[float, float, float] | None = None) -> None:
        pts = np.asarray(path, dtype=np.float64)
        if pts.ndim != 2 or pts.shape[0] < 2 or pts.shape[1] != 2:
            raise ValueError(f"{name}: path must be at least two [x, y] points")
        if not (speed > 0.0 and height > 0.0):
            raise ValueError(f"{name}: speed and height must be positive")
        self.name, self.start, self.reflectivity, self.retro, self.color = name, start, reflectivity, retro, color
        self.scale = height / HEIGHT
        round_trip = np.vstack([pts, pts[:1]] if loop else [pts, pts[-2::-1]])
        self._make_keyframes(round_trip, speed)
        # a whole number of strides per round, so that the legs do not jump where it starts again
        length = self._walked[-1]
        self.stride = length / max(1, round(length / (STRIDE * self.scale)))
        self.half = np.array([p.half for p in PARTS]) * self.scale   # (parts, 3)
        # No part ever reaches further than this from the body's axis (the caster's quick test).
        self.radius = max(math.hypot(p.half[0] * self.scale + p.swing * self.stride / 4.0,
                                     (abs(p.left) + p.half[1]) * self.scale) for p in PARTS)

    def _make_keyframes(self, pts: np.ndarray, speed: float) -> None:
        """Time, x, y, heading and distance walked at the end of every line and every turn of one round."""
        legs = np.diff(pts, axis=0)
        lengths = np.hypot(legs[:, 0], legs[:, 1])
        if (lengths < 1e-6).any():
            raise ValueError(f"{self.name}: two consecutive points of the path are the same")
        headings = np.arctan2(legs[:, 1], legs[:, 0])
        t, walked, yaw = 0.0, 0.0, float(headings[0])
        rows = [(t, *pts[0], yaw, walked)]
        for i, length in enumerate(lengths):
            t, walked = t + length / speed, walked + length
            rows.append((t, *pts[i + 1], yaw, walked))
            turn = math.remainder(headings[(i + 1) % len(headings)] - yaw, 2.0 * math.pi)   # the short way round
            if abs(turn) > 1e-9:
                t, yaw = t + abs(turn) / TURN_RATE, yaw + turn
                rows.append((t, *pts[i + 1], yaw, walked))
        self._t, self._x, self._y, self._yaw, self._walked = np.array(rows).T
        self.period = float(self._t[-1])

    def pose(self, t) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """x, y, heading (rad) and distance walked in this round, at `t` seconds since tick 0 (scalar or array)."""
        u = np.mod(np.asarray(t, dtype=np.float64) + self.start, self.period)
        return tuple(np.interp(u, self._t, v) for v in (self._x, self._y, self._yaw, self._walked))

    def part_offset(self, part: Part, walked) -> np.ndarray:
        """How far the part's centre is ahead of the body's axis, m."""
        phase = np.mod(walked / self.stride + part.phase, 1.0)
        # From a quarter stride ahead to a quarter behind while the foot stands, and back while it swings.
        return part.swing * self.stride / 4.0 * (np.abs(4.0 * phase - 2.0) - 1.0)

    def part_center(self, part: Part, pose) -> tuple[np.ndarray, np.ndarray, float]:
        """World position of a part's centre for a result of `pose`; its yaw is the person's heading."""
        x, y, yaw, walked = pose
        c, s = np.cos(yaw), np.sin(yaw)
        ahead, left = self.part_offset(part, walked), part.left * self.scale
        return x + c * ahead - s * left, y + s * ahead + c * left, part.up * self.scale


def body_name(person_index: int, part: Part) -> str:
    return f"person{person_index}_{part.name}"


class MocapPeople:
    """Moves the people of a MuJoCo model made from `scene.to_mjcf()` (one mocap body per part)."""

    HIDDEN = (0.0, 0.0, -1000.0)   # out of sight and of the LiDAR's range

    def __init__(self, scene, model) -> None:
        import mujoco
        self._scene = scene
        self._people = [(p, [int(model.body_mocapid[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name(i, part))])
                             for part in PARTS]) for i, p in enumerate(scene.people)]

    def place(self, data, t: float) -> None:
        """Set the mocap poses for `t` seconds since tick 0; the caller runs the kinematics."""
        shown = self._scene.people_shown
        for person, ids in self._people:
            if not shown:
                data.mocap_pos[ids] = self.HIDDEN
                continue
            pose = person.pose(t)
            quat = (math.cos(pose[2] / 2.0), 0.0, 0.0, math.sin(pose[2] / 2.0))
            for part, i in zip(PARTS, ids):
                data.mocap_pos[i] = person.part_center(part, pose)
                data.mocap_quat[i] = quat
