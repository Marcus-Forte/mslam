"""Ray casters against a `Scene`.

`BoxCaster` is the fast path: a vectorised slab test of N rays against the
scene's oriented boxes in numpy, with a different origin per ray (needed because
every LiDAR point is fired from the sensor pose at its own time, and at people who
walk meanwhile). MuJoCo's
`mj_multiRay` shares one origin between rays, so it cannot do that in one call;
`MujocoCaster` therefore loops `mj_ray` per point and is kept as the
cross-check (tests) and as `--caster mujoco`.
"""

from __future__ import annotations

import math
from typing import Protocol

import numpy as np

from .people import PARTS, MocapPeople
from .scene import KINDS, Scene


class Caster(Protocol):
    def cast(self, origins: np.ndarray, dirs: np.ndarray, min_range: float, max_range: float,
             t: np.ndarray | float = 0.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Distance along each unit direction (inf for a miss), |cos| of the incidence angle, and the index
        of the hit surface in `Scene.materials` (-1 for a miss). `t`: when each ray is fired, in seconds since
        tick 0 (one value, or one per ray), which decides where the people are."""
        ...


def _face_cos(center, half, c, s, p, d) -> float:
    """|cos| of the incidence angle of direction `d` on the face of an oriented box that contains point `p`."""
    rx, ry, rz = p[0] - center[0], p[1] - center[1], p[2] - center[2]
    lp = np.array([c * rx + s * ry, -s * rx + c * ry, rz])
    ld = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], d[2]])
    axis = int(np.argmax(np.abs(lp) / half))
    return float(abs(ld[axis]))


def _cast_boxes(origins, dirs, boxes, best):
    """Nearest hits on `boxes`, (index, centre, half extents, cosine and sine of the yaw) each, that are nearer than
    `best`: the new `best`, |cos| of the incidence angle and box index (-1 for none). Centre, cosine and sine are
    numbers, or arrays with one value per ray for a box that moves."""
    best_cos = np.zeros(len(best))
    best_idx = np.full(len(best), -1, dtype=np.int64)
    ox, oy, oz = origins[:, 0], origins[:, 1], origins[:, 2]
    dx, dy, dz = dirs[:, 0], dirs[:, 1], dirs[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        for k, (cx, cy, cz), (hx, hy, hz), c, s in boxes:
            rx, ry, rz = ox - cx, oy - cy, oz - cz
            # world -> box frame: R(yaw)^T
            lox, loy = c * rx + s * ry, -s * rx + c * ry
            ldx, ldy = c * dx + s * dy, -s * dx + c * dy
            ix, iy, iz = 1.0 / ldx, 1.0 / ldy, 1.0 / dz
            tx1, tx2 = (-hx - lox) * ix, (hx - lox) * ix
            ty1, ty2 = (-hy - loy) * iy, (hy - loy) * iy
            tz1, tz2 = (-hz - rz) * iz, (hz - rz) * iz
            txn, txf = np.minimum(tx1, tx2), np.maximum(tx1, tx2)
            tyn, tyf = np.minimum(ty1, ty2), np.maximum(ty1, ty2)
            tzn, tzf = np.minimum(tz1, tz2), np.maximum(tz1, tz2)
            tn = np.maximum(np.maximum(txn, tyn), tzn)
            tf = np.minimum(np.minimum(txf, tyf), tzf)
            # An origin inside the box (tn < 0) is not a hit of this box. A hit nearer than min_range
            # still hides what is behind it; the caster rejects it after the nearest box is known.
            hit = (tn <= tf) & (tn >= 0.0) & (tn < best)
            if not hit.any():
                continue
            best = np.where(hit, tn, best)
            # entry face: the axis with the largest near distance
            axis_x = (txn >= tyn) & (txn >= tzn)
            axis_y = ~axis_x & (tyn >= tzn)
            cosv = np.where(axis_x, np.abs(ldx), np.where(axis_y, np.abs(ldy), np.abs(dz)))
            best_cos = np.where(hit, cosv, best_cos)
            best_idx = np.where(hit, k, best_idx)
    return best, best_cos, best_idx


def _rays_near(origins, dirs, x, y, radius: float) -> np.ndarray:
    """Indices of the rays that pass within `radius` of the vertical line at (x, y), or start there."""
    rx, ry = x - origins[:, 0], y - origins[:, 1]
    dx, dy = dirs[:, 0], dirs[:, 1]
    across, along = rx * dy - ry * dx, rx * dx + ry * dy         # both times the ray's horizontal length
    return np.flatnonzero((across * across <= radius * radius * (dx * dx + dy * dy))
                          & ((along >= 0.0) | (rx * rx + ry * ry <= radius * radius)))


class BoxCaster:
    def __init__(self, scene: Scene) -> None:
        self.boxes = [(k, b.center, b.half, math.cos(b.yaw), math.sin(b.yaw)) for k, b in enumerate(scene.boxes)]
        self.scene = scene
        self.n_surfaces = len(scene.materials())

    def cast(self, origins, dirs, min_range=0.1, max_range=40.0, t=0.0):
        best, best_cos, best_idx = _cast_boxes(origins, dirs, self.boxes, np.full(len(origins), np.inf))
        times = np.broadcast_to(np.asarray(t, dtype=np.float64), len(origins))
        for i, person in enumerate(self.scene.visible_people()):   # (asked once: a scan has all of them or none)
            # every ray meets the person where they are at its own time; few do, and only those are cast at the body
            x, y, _, _ = person.pose(times)
            near = _rays_near(origins, dirs, x, y, person.radius)
            r, cosv, idx = _cast_boxes(origins[near], dirs[near], self._parts(i, times[near]), best[near])
            hit = idx >= 0
            best[near[hit]], best_cos[near[hit]], best_idx[near[hit]] = r[hit], cosv[hit], idx[hit]
        ok = (best >= min_range) & (best <= max_range)
        return np.where(ok, best, np.inf), np.where(ok, best_cos, 0.0), np.where(ok, best_idx, -1)

    def _parts(self, i: int, t: np.ndarray) -> list[tuple]:
        """The boxes of person `i` for rays fired at the times `t`."""
        person = self.scene.people[i]
        pose = person.pose(t)
        c, s = np.cos(pose[2]), np.sin(pose[2])
        first = len(self.boxes) + i * len(PARTS)
        return [(first + j, person.part_center(part, pose), person.half[j], c, s) for j, part in enumerate(PARTS)]


class MujocoCaster:
    """Reference caster: `mujoco.mj_ray` per point (slow in Python, exact)."""

    def __init__(self, scene: Scene) -> None:
        import mujoco

        self._mj = mujoco
        self.model = mujoco.MjModel.from_xml_string(scene.to_mjcf())
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.sensor_body = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "sensor")
        self._geomid = np.zeros(1, dtype=np.int32)
        # geom name "<kind>_<i>" -> box index i (the sensor's own geoms are excluded from the casts)
        self._box_of_geom = np.full(self.model.ngeom, -1, dtype=np.int64)
        for g in range(self.model.ngeom):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
            tail = name.rsplit("_", 1)[-1]
            if name.split("_", 1)[0] in KINDS and tail.isdigit():
                self._box_of_geom[g] = int(tail)
        self.n_surfaces = len(scene.materials())
        self._scene_people, self._people = scene.people, MocapPeople(scene, self.model)
        self._boxes = [(np.array(b.center), np.array(b.half), math.cos(b.yaw), math.sin(b.yaw)) for b in scene.boxes]

    def _surface(self, k: int, t: float) -> tuple[np.ndarray, np.ndarray, float, float]:
        """Centre, half extents, cosine and sine of the yaw of surface `k` at time `t`."""
        if k < len(self._boxes):
            return self._boxes[k]
        i, j = divmod(k - len(self._boxes), len(PARTS))
        person = self._scene_people[i]
        pose = person.pose(t)
        return np.array(person.part_center(PARTS[j], pose)), person.half[j], math.cos(pose[2]), math.sin(pose[2])

    def cast(self, origins, dirs, min_range=0.1, max_range=40.0, t=0.0):
        mj = self._mj
        n = origins.shape[0]
        out = np.full(n, np.inf)
        cos = np.zeros(n)
        idx = np.full(n, -1, dtype=np.int64)
        times = np.broadcast_to(np.asarray(t, dtype=np.float64), n)
        for i in range(n):
            if self._scene_people:
                self._people.place(self.data, times[i])
                mj.mj_kinematics(self.model, self.data)
            d = mj.mj_ray(self.model, self.data, origins[i], dirs[i], None, 1, self.sensor_body, self._geomid)
            if d >= 0.0 and min_range <= d <= max_range:
                k = int(self._box_of_geom[self._geomid[0]])
                out[i], idx[i] = d, k
                if k >= 0:
                    cos[i] = _face_cos(*self._surface(k, times[i]), origins[i] + d * dirs[i], dirs[i])
        return out, cos, idx
