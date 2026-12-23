import struct
import zlib

import mujoco
import numpy as np
import pytest

from msim.raycast import BoxCaster, MujocoCaster
from msim.scene import scene_from_dict

AXES = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "down": (0, 0, -1), "up": (0, 0, 1)}
# single_room: inner walls +-1.9, floor z = 0, ceiling inner face z = 2.8, sensor at z = 1
EXPECTED = {"+x": 1.9, "-x": 1.9, "+y": 1.9, "-y": 1.9, "down": 1.0, "up": 1.8}


@pytest.mark.parametrize("caster_cls", [BoxCaster, MujocoCaster])
def test_known_room_distances(single_room, caster_cls):
    c = caster_cls(single_room)
    names = list(AXES)
    o = np.tile([0.0, 0.0, 1.0], (len(names), 1))
    d = np.array([AXES[n] for n in names], float)
    r, _, _ = c.cast(o, d, 0.1, 40.0)
    for n, v in zip(names, r):
        assert v == pytest.approx(EXPECTED[n], abs=1e-9), n


def test_diagonal_and_incidence(single_room):
    c = BoxCaster(single_room)
    d = np.array([[np.cos(np.pi / 6), np.sin(np.pi / 6), 0.0]])
    r, cos, _ = c.cast(np.array([[0.0, 0.0, 1.0]]), d, 0.1, 40.0)
    assert r[0] == pytest.approx(1.9 / np.cos(np.pi / 6))
    assert cos[0] == pytest.approx(np.cos(np.pi / 6))


def test_range_limits(single_room):
    c = BoxCaster(single_room)
    o, d = np.array([[0.0, 0.0, 1.0]]), np.array([[1.0, 0.0, 0.0]])
    assert np.isinf(c.cast(o, d, 0.1, 1.5)[0][0])                # beyond max range: miss
    assert np.isinf(c.cast(o, d, 2.0, 40.0)[0][0])               # nearer than min range: miss


def test_box_and_mujoco_agree_on_random_rays(two_rooms):
    rng = np.random.default_rng(3)
    n = 3000
    o = np.column_stack([rng.uniform(-3.5, 9.5, n), rng.uniform(-2.5, 2.5, n), rng.uniform(0.3, 2.5, n)])
    # an origin inside a solid is outside the contract (MuJoCo and the slab test treat it differently)
    o = o[[not two_rooms.collides(p, 1e-6) for p in o]]
    n = len(o)
    d = rng.normal(size=(n, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    a, ca, ia = BoxCaster(two_rooms).cast(o, d, 0.1, 40.0)
    b, cb, ib = MujocoCaster(two_rooms).cast(o, d, 0.1, 40.0)
    assert n > 2500
    assert np.array_equal(np.isfinite(a), np.isfinite(b))
    both = np.isfinite(a)
    assert np.abs(a[both] - b[both]).max() < 1e-6
    assert np.array_equal(ia, ib)                                 # same surface hit
    assert np.abs(ca[both] - cb[both]).max() < 1e-6               # same incidence angle


def test_mjcf_loads_and_counts(two_rooms):
    model = mujoco.MjModel.from_xml_string(two_rooms.to_mjcf())
    assert model.ngeom == len(two_rooms.boxes) + 2               # + sensor body and nose
    assert model.nmocap == 1


def test_doorway_is_open(two_rooms):
    c = BoxCaster(two_rooms)
    # from room A towards +x: through the doorway (y = 0) reaches room B's east wall (inner face x = 9.9),
    # beside it (y = 1.0) hits the shared wall's inner face (x = 3.9)
    o = np.array([[0.0, 0.0, 1.2], [0.0, 1.0, 1.2]])
    d = np.array([[1.0, 0.0, 0.0]] * 2)
    r, _, _ = c.cast(o, d, 0.1, 40.0)
    assert r[1] == pytest.approx(3.9)
    assert r[0] > 9.0                                            # may be cut by a box in B, never by the wall
    # above the doorway there is the lintel (opening height 2.1)
    r2, _, _ = c.cast(np.array([[0.0, 0.0, 2.4]]), np.array([[1.0, 0.0, 0.0]]), 0.1, 40.0)
    assert r2[0] == pytest.approx(3.9)


def test_invalid_scenes():
    with pytest.raises(ValueError):
        scene_from_dict({"walls": []})
    with pytest.raises(ValueError):
        scene_from_dict({"walls": [{"from": [0, 0], "to": [0, 0]}]})
    with pytest.raises(ValueError):
        scene_from_dict({"walls": [{"from": [0, 0], "to": [2, 0], "openings": [{"at": 1.9, "width": 1.0}]}]})
    with pytest.raises(ValueError):
        scene_from_dict({"rooms": [{"polygon": [[0, 0], [1, 0]]}]})


def _png(path, rgb=(200, 30, 30), n=4):
    """A minimal n x n RGB PNG (no imaging library needed)."""
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data))
    rows = b"".join(b"\0" + bytes(rgb) * n for _ in range(n))
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", n, n, 8, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b""))


def test_colors_and_images_are_for_drawing_only(tmp_path):
    _png(tmp_path / "a.png")
    plain = {"walls": [{"from": [0, 0], "to": [4, 0]}], "boxes": [{"name": "b", "center": [2, 2], "size": [1, 1, 1]}]}
    painted = {"walls": [{"from": [0, 0], "to": [4, 0], "color": [0.1, 0.2, 0.3]}],
               "boxes": [{"name": "b", "center": [2, 2], "size": [1, 1, 1], "faces": {"-y": "a.png", "+z": "a.png"}}],
               "colors": {"floor": [0.5, 0.5, 0.5], "obstacle": [0.9, 0.8, 0.1]}, "floor_image": "a.png"}
    a, b = scene_from_dict(plain), scene_from_dict(painted, tmp_path)
    assert "texture" not in a.to_mjcf() and "headlight" not in a.to_mjcf()     # scenes without colours are untouched
    o = np.tile([2.0, 0.8, 0.5], (500, 1))
    d = np.random.default_rng(0).normal(size=(500, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    for x, y in zip(BoxCaster(a).cast(o, d), BoxCaster(b).cast(o, d)):
        assert np.array_equal(x, y)
    assert [s.reflectivity for s in a.boxes] == [s.reflectivity for s in b.boxes]
    model = mujoco.MjModel.from_xml_string(b.to_mjcf())
    assert model.ntex == 2                                        # the box and the floor
    wall = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "wall_0")
    assert model.geom_rgba[wall] == pytest.approx([0.1, 0.2, 0.3, 1.0])
    # the faces without an image have the box's colour, here the one of its kind
    first = model.tex_adr[0]
    n = model.tex_height[0] * model.tex_width[0] * 3
    pixels = {tuple(int(v) for v in p) for p in model.tex_data[first:first + n].reshape(-1, 3)}
    assert (200, 30, 30) in pixels and len(pixels) == 2
    assert max(abs(v - w) for v, w in zip((pixels - {(200, 30, 30)}).pop(), (229.5, 204, 25.5))) <= 1


def test_invalid_colors_and_images(tmp_path):
    def scene(**box):
        return scene_from_dict({"boxes": [{"center": [0, 0], "size": [1, 1, 1], **box}]}, tmp_path)
    with pytest.raises(ValueError, match="color"):
        scene(color=[1.0, 0.0])
    with pytest.raises(ValueError, match="color"):
        scene(color=[200, 30, 30])                                # 0..1, not 0..255
    with pytest.raises(ValueError, match="faces"):
        scene(faces={"front": "a.png"})
    with pytest.raises(ValueError, match="not found"):
        scene(faces={"-y": "missing.png"})
