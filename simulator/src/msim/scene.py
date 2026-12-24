"""Floor-plan scenes: YAML -> oriented boxes -> MJCF.

A scene is a set of oriented boxes (walls, door lintels, obstacles, floor,
ceiling). The same list feeds the numpy ray caster (`raycast.BoxCaster`) and the
MJCF written for MuJoCo (the viewer and the cross-check caster), so the two
cannot disagree about the geometry.

YAML format (lengths in metres, angles in degrees, z up):

    name: two_rooms
    wall_height: 2.8          # default for all walls
    wall_thickness: 0.2       # default; a wall's centre line is the segment
    floor: true
    ceiling: true
    start: {position: [x, y, z], yaw_deg: 0}
    walls:                    # free segments
      - from: [0, 0]
        to: [6, 0]
        thickness: 0.2        # optional overrides: thickness, height
        openings:             # doors/windows: centre distance `at` from `from`
          - {at: 2.0, width: 1.0, height: 2.1, sill: 0.0}
    rooms:                    # closed polygons; every edge is a wall
      - name: a
        polygon: [[0, 0], [6, 0], [6, 5], [0, 5]]
        openings: [{edge: 1, at: 2.5, width: 1.0, height: 2.1}]   # edge i = pts[i] -> pts[i+1]
    boxes:                    # free-standing obstacles
      - {name: crate, center: [2, 2], size: [0.6, 0.6, 0.8], yaw_deg: 30, z: 0.0}
    people:                   # walkers (see `people.py`); path in x, y on the floor (z = 0)
      - {name: ann, path: [[1, 1], [5, 1], [5, 4]]}         # there and back
      - {name: bob, path: [[1, 4], [3, 4], [3, 2]], loop: true,   # round and round
         speed: 1.2, start: 0.0, height: 1.75}              # defaults: m/s, s into the walk at time 0, m

Surface reflectivity (diffuse reflectance at the Mid360's 905 nm, 0..1; see `reflectivity.py`):

    reflectivity: {wall: 0.4, floor: 0.2, ceiling: 0.45, obstacle: 0.3, person: 0.4}   # per-kind defaults (these)
    walls:   [{from: .., to: .., reflectivity: 0.1}]                      # per wall / room / box / person override
    boxes:   [{name: sign, ..., retroreflective: true}]                    # retro-reflector: intensity 151..255

Appearance in the viewer (optional; the LiDAR never uses it, `reflectivity` is what sets the intensity):

    colors: {floor: [0.6, 0.6, 0.55], obstacle: [0.5, 0.4, 0.3]}           # RGB 0..1, per-kind defaults
    boxes:   [{name: crate, ..., color: [0.7, 0.5, 0.3],                   # per wall / room / box
               faces: {-y: img/front.png, +z: img/top.png}}]               # images on faces, boxes only
    people:  [{name: ann, ..., color: [0.2, 0.4, 0.7]}]                    # the torso; the legs are darker
    floor_image: img/floor.png                                             # the whole floor slab, margin included

`faces` are in the box's own axes; paths are relative to the scene file. Images are square PNGs, all of one
size per box, stretched over the face; the other faces keep `color`. They are stored the way MuJoCo's cube maps
want them, not upright: seen from outside with z up, `-y` is upright, `+y` is turned by 180 degrees, `+x` by 90
counter-clockwise and `-x` by 90 clockwise; `+z` (and the floor) has x to the right and y up.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any
from xml.sax.saxutils import quoteattr

import numpy as np
import yaml

from .people import HEIGHT, PARTS, Person, body_name

SLAB = 0.1  # thickness of the floor and ceiling slabs


@dataclass(frozen=True)
class Box:
    """Oriented box: yaw about z only, `half` = half extents along its own axes."""

    name: str
    center: tuple[float, float, float]
    half: tuple[float, float, float]
    yaw: float = 0.0  # rad
    kind: str = "wall"  # wall | obstacle | floor | ceiling
    reflectivity: float = 0.4  # diffuse reflectance at 905 nm, 0..1
    retro: bool = False        # retro-reflector (Livox reports 151..255)
    color: tuple[float, float, float] | None = None       # viewer only, RGB 0..1; None = the kind's default
    faces: dict[str, str] = field(default_factory=dict)   # viewer only, face ("+x".."-z") -> PNG path


KINDS = ("wall", "obstacle", "floor", "ceiling", "person")
# Defaults per kind, calibrated so that the `two_rooms_loop` run has about the median intensity of the real
# `living_room_garden` recording (48); real indoor surfaces read darker than their nominal reflectance would
# suggest (a white wall at 80 % would read 120 head-on, the recording's 99th percentile is 99).
DEFAULT_REFLECTIVITY = {"wall": 0.4, "floor": 0.2, "ceiling": 0.45, "obstacle": 0.3, "person": 0.4}
# Box face -> the file attribute of a MuJoCo cube texture that covers it (texuniform="false").
FACE_FILES = {"+x": "fileright", "-x": "fileleft", "+y": "fileup", "-y": "filedown", "+z": "filefront", "-z": "fileback"}


@dataclass
class Scene:
    name: str
    boxes: list[Box] = field(default_factory=list)
    wall_height: float = 2.8
    start_position: tuple[float, float, float] = (0.0, 0.0, 1.0)
    start_yaw: float = 0.0  # rad
    people: list[Person] = field(default_factory=list)   # they move, so they are not in `boxes`
    people_shown: bool = True   # may change while the simulation runs; hidden people walk on, unseen by every sensor

    def visible_people(self) -> list[Person]:
        return self.people if self.people_shown else []

    def materials(self) -> list[tuple[float, bool]]:
        """(reflectivity, retro) of every surface a caster can report: the boxes, then each person's PARTS."""
        return ([(b.reflectivity, b.retro) for b in self.boxes]
                + [(p.reflectivity, p.retro) for p in self.people for _ in PARTS])

    # ---- geometry queries -------------------------------------------------
    def solids(self) -> list[Box]:
        """Boxes the sensor body collides with (not floor and ceiling)."""
        return [b for b in self.boxes if b.kind in ("wall", "obstacle")]

    def collides(self, p, radius: float) -> bool:
        """True if a sphere of `radius` at `p` touches a wall/obstacle or leaves the floor/ceiling."""
        if p[2] < radius or p[2] > self.wall_height - radius:
            return True
        for b in self.solids():
            c, s = math.cos(-b.yaw), math.sin(-b.yaw)
            dx, dy, dz = p[0] - b.center[0], p[1] - b.center[1], p[2] - b.center[2]
            lx, ly, lz = c * dx - s * dy, s * dx + c * dy, dz
            qx = max(abs(lx) - b.half[0], 0.0)
            qy = max(abs(ly) - b.half[1], 0.0)
            qz = max(abs(lz) - b.half[2], 0.0)
            if qx * qx + qy * qy + qz * qz < radius * radius:
                return True
        return False

    def bounds_xy(self) -> tuple[np.ndarray, np.ndarray]:
        pts = []
        for b in self.boxes:
            if b.kind in ("floor", "ceiling"):
                continue
            c, s = math.cos(b.yaw), math.sin(b.yaw)
            for sx in (-1, 1):
                for sy in (-1, 1):
                    pts.append((b.center[0] + c * sx * b.half[0] - s * sy * b.half[1],
                                b.center[1] + s * sx * b.half[0] + c * sy * b.half[1]))
        a = np.array(pts)
        return a.min(0), a.max(0)

    # ---- MJCF ---------------------------------------------------------------
    def to_mjcf(self) -> str:
        """MJCF with one box geom per Box plus a mocap body `sensor` and one per body part of the people (no physics
        is run). A geom is named `<kind>_<surface index>`, the index being that of `materials`."""
        colors = {"wall": "0.75 0.72 0.65 1", "obstacle": "0.55 0.40 0.30 1",
                  "floor": "0.35 0.38 0.40 1", "ceiling": "0.8 0.85 0.9 0.12", "person": "0.25 0.45 0.70 1"}
        light = '    <light pos="0 0 6" dir="0 0 -1" diffuse="0.8 0.8 0.8"/>'
        headlight = ""
        if any(b.color or b.faces for b in self.boxes):   # even light, so that the colours read as given
            headlight = '<headlight ambient="0.55 0.55 0.55" diffuse="0.3 0.3 0.3" specular="0 0 0"/>'
            light = '    <light directional="true" pos="0 0 6" dir="0.3 0.5 -1" diffuse="0.3 0.3 0.3" specular="0 0 0"/>'
        assets, geoms = [], []
        for i, b in enumerate(self.boxes):
            look = 'rgba="%s"' % (colors[b.kind] if b.color is None else "%.3f %.3f %.3f %s" % (*b.color, colors[b.kind].split()[3]))
            if b.faces:
                rgb = "%.3f %.3f %.3f" % b.color if b.color else colors[b.kind].rsplit(" ", 1)[0]
                files = " ".join(f"{FACE_FILES[f]}={quoteattr(p)}" for f, p in b.faces.items())
                assets += ['    <texture name="tex_%d" type="cube" rgb1="%s" %s/>' % (i, rgb, files),
                           '    <material name="mat_%d" texture="tex_%d" texuniform="false" specular="0"/>' % (i, i)]
                look = 'material="mat_%d"' % i
            geoms.append(
                '    <geom name=%s type="box" pos="%.6f %.6f %.6f" size="%.6f %.6f %.6f" '
                'euler="0 0 %.9f" %s contype="0" conaffinity="0"/>'
                % (quoteattr(f"{b.kind}_{i}"), *b.center, *b.half, b.yaw, look))
        lines = [
            '<mujoco model=%s>' % quoteattr(self.name),
            '  <compiler angle="radian"/>',
            '  <visual><global offwidth="1280" offheight="720"/>%s</visual>' % headlight,
            *(["  <asset>", *assets, "  </asset>"] if assets else []),
            '  <worldbody>',
            light,
            *geoms,
        ]
        x, y, z = self.start_position
        lines += [
            '    <body name="sensor" mocap="true" pos="%.6f %.6f %.6f">' % (x, y, z),
            '      <geom name="sensor_body" type="box" size="0.06 0.06 0.04" rgba="0.9 0.2 0.1 1" contype="0" conaffinity="0"/>',
            '      <geom name="sensor_nose" type="box" pos="0.09 0 0" size="0.04 0.02 0.02" rgba="1 1 0.1 1" contype="0" conaffinity="0"/>',
            '    </body>',
            *self._people_mjcf(tuple(float(v) for v in colors["person"].split()[:3])),
            '  </worldbody>',
            '</mujoco>',
        ]
        return "\n".join(lines) + "\n"

    def _people_mjcf(self, default_color: tuple[float, float, float]) -> list[str]:
        """One mocap body per body part, at its place at time 0 (`people.MocapPeople` moves them)."""
        lines, surface = [], len(self.boxes)
        for i, person in enumerate(self.people):
            pose = person.pose(0.0)
            for part, half in zip(PARTS, person.half):
                rgb = [min(1.0, part.shade * c) for c in person.color or default_color]
                lines += ['    <body name="%s" mocap="true" pos="%.6f %.6f %.6f" euler="0 0 %.9f">'
                          % (body_name(i, part), *person.part_center(part, pose), pose[2]),
                          '      <geom name="person_%d" type="box" size="%.6f %.6f %.6f" rgba="%.3f %.3f %.3f 1" '
                          'contype="0" conaffinity="0"/>' % (surface, *half, *rgb),
                          '    </body>']
                surface += 1
        return lines


# ---------------------------------------------------------------------------
# YAML -> Scene
# ---------------------------------------------------------------------------

def _num(d: dict[str, Any], key: str, default: float | None = None) -> float:
    v = d.get(key, default)
    if v is None:
        raise ValueError(f"missing key '{key}' in {d}")
    return float(v)


def _reflectivity(v: Any, where: str) -> float:
    r = float(v)
    if not 0.0 <= r <= 1.0:
        raise ValueError(f"{where}: reflectivity must be in [0, 1] (diffuse reflectance), got {v}")
    return r


def _color(v: Any, where: str) -> tuple[float, float, float]:
    if not isinstance(v, (list, tuple)) or len(v) != 3 or not all(0.0 <= float(c) <= 1.0 for c in v):
        raise ValueError(f"{where}: color must be [red, green, blue] in 0..1, got {v}")
    return (float(v[0]), float(v[1]), float(v[2]))


def _image(v: Any, base: Path, where: str) -> str:
    p = (base / str(v)).resolve()
    if not p.is_file():
        raise ValueError(f"{where}: image not found: {p}")
    return str(p)


def _faces(v: Any, base: Path, where: str) -> dict[str, str]:
    if not isinstance(v, dict) or set(v) - set(FACE_FILES):
        raise ValueError(f"{where}: faces must map some of {tuple(FACE_FILES)} to an image, got {v}")
    return {f: _image(p, base, f"{where}.faces.{f}") for f, p in v.items()}


def _opening_spans(openings: list[dict], length: float, height: float) -> list[tuple[float, float, float, float]]:
    """(start, end) along the wall and (sill, top) of each opening, sorted; they must fit and not overlap."""
    ops = []
    for o in openings:
        at, w = _num(o, "at"), _num(o, "width")
        top, sill = _num(o, "height", 2.1), _num(o, "sill", 0.0)
        a, b = at - w / 2.0, at + w / 2.0
        if w <= 0 or a < 0 or b > length or not (0.0 <= sill < top < height + 1e-9):
            raise ValueError(f"opening {o} does not fit a wall of length {length:.3f} and height {height:.3f}")
        ops.append((a, b, sill, min(top, height)))
    ops.sort()
    for (_, b0, _, _), (a1, _, _, _) in zip(ops, ops[1:]):
        if a1 < b0:
            raise ValueError("overlapping openings")
    return ops


def _wall_boxes(p0, p1, thickness: float, height: float, openings: list[dict], prefix: str,
                reflectivity: float = DEFAULT_REFLECTIVITY["wall"], retro: bool = False,
                color: tuple[float, float, float] | None = None) -> list[Box]:
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    seg = p1 - p0
    length = float(np.hypot(*seg))
    if length <= 0.0:
        raise ValueError(f"zero-length wall {p0} -> {p1}")
    if thickness <= 0.0 or height <= 0.0:
        raise ValueError("wall thickness and height must be positive")
    u = seg / length
    yaw = math.atan2(seg[1], seg[0])
    ops = _opening_spans(openings, length, height)

    # pieces: (s0, s1, z0, z1); the wall's two outer ends grow by t/2 so corners close
    pieces: list[tuple[float, float, float, float]] = []
    cursor = 0.0
    for a, b, sill, top in ops:
        if a > cursor:
            pieces.append((cursor, a, 0.0, height))
        if sill > 0.0:
            pieces.append((a, b, 0.0, sill))
        if top < height:
            pieces.append((a, b, top, height))
        cursor = b
    if cursor < length:
        pieces.append((cursor, length, 0.0, height))

    boxes = []
    for k, (s0, s1, z0, z1) in enumerate(pieces):
        e0 = s0 - (thickness / 2.0 if s0 == 0.0 else 0.0)
        e1 = s1 + (thickness / 2.0 if s1 == length else 0.0)
        mid = p0 + u * (e0 + e1) / 2.0
        boxes.append(Box(f"{prefix}_{k}", (float(mid[0]), float(mid[1]), (z0 + z1) / 2.0),
                         ((e1 - e0) / 2.0, thickness / 2.0, (z1 - z0) / 2.0), yaw, "wall", reflectivity, retro, color))
    return boxes


class _Surfaces:
    """The per-kind `reflectivity` and `colors` tables of a scene, and what a wall, room or box makes of them."""

    def __init__(self, d: dict[str, Any]) -> None:
        refl = _kind_table(d, "reflectivity", "a value in [0, 1]")
        self.reflectivity = {k: _reflectivity(refl.get(k, v), f"reflectivity.{k}")
                             for k, v in DEFAULT_REFLECTIVITY.items()}
        self.colors = {k: _color(v, f"colors.{k}") for k, v in _kind_table(d, "colors", "[red, green, blue]").items()}

    def of(self, item: dict, kind: str, where: str) -> tuple[float, bool, tuple[float, float, float] | None]:
        """(reflectivity, retroreflective, color) of `item`, which may override its kind's."""
        return (_reflectivity(item.get("reflectivity", self.reflectivity[kind]), where),
                bool(item.get("retroreflective", False)),
                _color(item["color"], where) if "color" in item else self.colors.get(kind))


def _kind_table(d: dict[str, Any], key: str, values: str) -> dict:
    table = d.get(key, {}) or {}
    if not isinstance(table, dict) or set(table) - set(KINDS):
        raise ValueError(f"'{key}' must map some of {KINDS} to {values}, got {table}")
    return table


def _free_walls(d: dict[str, Any], height: float, thick: float, surfaces: _Surfaces) -> list[Box]:
    boxes: list[Box] = []
    for i, w in enumerate(d.get("walls", []) or []):
        boxes += _wall_boxes(w["from"], w["to"], float(w.get("thickness", thick)),
                             float(w.get("height", height)), w.get("openings", []) or [], f"wall{i}",
                             *surfaces.of(w, "wall", f"walls[{i}]"))
    return boxes


def _room_walls(d: dict[str, Any], height: float, thick: float, surfaces: _Surfaces) -> list[Box]:
    boxes: list[Box] = []
    for r_i, r in enumerate(d.get("rooms", []) or []):
        poly = r["polygon"]
        if len(poly) < 3:
            raise ValueError("a room polygon needs at least 3 points")
        n = len(poly)
        per_edge: dict[int, list[dict]] = {}
        for o in r.get("openings", []) or []:
            e = int(o["edge"])
            if not 0 <= e < n:
                raise ValueError(f"opening edge {e} out of range for room {r.get('name', r_i)}")
            per_edge.setdefault(e, []).append(o)
        rname = r.get("name", f"room{r_i}")
        r_surface = surfaces.of(r, "wall", f"rooms[{r_i}]")
        for e in range(n):
            boxes += _wall_boxes(poly[e], poly[(e + 1) % n], float(r.get("thickness", thick)),
                                 float(r.get("height", height)), per_edge.get(e, []), f"{rname}_e{e}",
                                 *r_surface)
    return boxes


def _obstacles(d: dict[str, Any], base: Path, surfaces: _Surfaces) -> list[Box]:
    boxes: list[Box] = []
    for i, b in enumerate(d.get("boxes", []) or []):
        sx, sy, sz = (float(v) for v in b["size"])
        if min(sx, sy, sz) <= 0:
            raise ValueError("box sizes must be positive")
        z0 = float(b.get("z", 0.0))
        boxes.append(Box(str(b.get("name", f"box{i}")),
                         (float(b["center"][0]), float(b["center"][1]), z0 + sz / 2.0),
                         (sx / 2.0, sy / 2.0, sz / 2.0), math.radians(float(b.get("yaw_deg", 0.0))), "obstacle",
                         *surfaces.of(b, "obstacle", f"boxes[{i}]"), _faces(b.get("faces", {}), base, f"boxes[{i}]")))
    return boxes


def _people(d: dict[str, Any], surfaces: _Surfaces) -> list[Person]:
    return [Person(str(p.get("name", f"person{i}")), p["path"], _num(p, "speed", 1.2), bool(p.get("loop", False)),
                   _num(p, "start", 0.0), _num(p, "height", HEIGHT), *surfaces.of(p, "person", f"people[{i}]"))
            for i, p in enumerate(d.get("people", []) or [])]


def _add_floor_and_ceiling(scene: Scene, d: dict[str, Any], base: Path, surfaces: _Surfaces,
                           center: np.ndarray, half: np.ndarray) -> None:
    """The two slabs (unless switched off), over the walls' bounds plus the margin."""
    refl, cols = surfaces.reflectivity, surfaces.colors
    if d.get("floor", True):
        scene.boxes.append(Box("floor", (center[0], center[1], -SLAB / 2.0), (half[0], half[1], SLAB / 2.0), 0.0,
                               "floor", refl["floor"], False, cols.get("floor"),
                               {"+z": _image(d["floor_image"], base, "floor_image")} if "floor_image" in d else {}))
    if d.get("ceiling", True):
        scene.boxes.append(Box("ceiling", (center[0], center[1], scene.wall_height + SLAB / 2.0),
                               (half[0], half[1], SLAB / 2.0), 0.0, "ceiling", refl["ceiling"], False,
                               cols.get("ceiling")))


def scene_from_dict(d: dict[str, Any], base: str | Path = ".") -> Scene:
    """`base` is the folder that image paths are relative to."""
    base = Path(base)
    name = str(d.get("name", "scene"))
    height = float(d.get("wall_height", 2.8))
    thick = float(d.get("wall_thickness", 0.2))
    surfaces = _Surfaces(d)
    boxes = (_free_walls(d, height, thick, surfaces) + _room_walls(d, height, thick, surfaces)
             + _obstacles(d, base, surfaces))
    if not boxes:
        raise ValueError("scene has no walls, rooms or boxes")

    scene = Scene(name=name, boxes=boxes, wall_height=height, people=_people(d, surfaces))
    lo, hi = scene.bounds_xy()
    margin = float(d.get("margin", 1.0))
    c = (lo + hi) / 2.0
    _add_floor_and_ceiling(scene, d, base, surfaces, c, (hi - lo) / 2.0 + margin)
    st = d.get("start", {}) or {}
    pos = st.get("position", [float(c[0]), float(c[1]), 1.0])
    scene.start_position = (float(pos[0]), float(pos[1]), float(pos[2]))
    scene.start_yaw = math.radians(float(st.get("yaw_deg", 0.0)))
    return scene


def load_scene(path: str | Path) -> Scene:
    with open(path) as f:
        d = yaml.safe_load(f)
    if not isinstance(d, dict):
        raise ValueError(f"{path}: expected a mapping at the top level")
    return scene_from_dict(d, Path(path).parent)


def write_mjcf(scene: Scene, path: str | Path) -> None:
    Path(path).write_text(scene.to_mjcf())
