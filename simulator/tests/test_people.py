"""People walking through a scene: the walk, the casters, the camera and the office's routes."""

from pathlib import Path
from types import SimpleNamespace

import mujoco.viewer
import numpy as np
import pytest

from msim import viewer
from msim.app import SimOptions, Simulation
from msim.camera import CameraConfig, CameraRenderer
from msim.motion import GameController, load_trajectory
from msim.people import PARTS, Person
from msim.raycast import BoxCaster, MujocoCaster
from msim.reflectivity import ReflectivityModel
from msim.scene import load_scene, scene_from_dict
from msim.sensors import LidarModel

from test_camera import gl, history_from  # noqa: F401  (gl is a fixture)
from test_sensors import FixedPattern, const_kin, fill_history

ROOT = Path(__file__).resolve().parents[1]
WALLS = [{"from": [-6, -4], "to": [-6, 4]}, {"from": [6, -4], "to": [6, 4]}]


def scene_with(*people, **extra):
    return scene_from_dict({"walls": WALLS, "people": list(people), **extra})


@pytest.fixture(scope="module")
def office():
    return load_scene(ROOT / "scenes" / "office.yaml")


def test_there_and_back_at_constant_speed():
    p = Person("p", [[0, 0], [3, 0]], speed=1.5)
    # 2 s out, 1 s to turn round (180 deg/s), 2 s back, 1 s to turn
    assert p.period == pytest.approx(6.0)
    x, y, yaw, _ = p.pose(np.array([0.0, 1.0, 2.0, 2.5, 4.0, 5.0, 6.0 + 1.0]))
    assert np.allclose(x, [0, 1.5, 3, 3, 1.5, 0, 1.5]) and np.allclose(y, 0)
    assert np.allclose(np.abs(np.cos(yaw)), [1, 1, 1, 0, 1, 1, 1], atol=1e-9)
    assert np.cos(yaw[4]) == pytest.approx(-1.0)                 # walks forward on the way back
    assert Person("q", [[0, 0], [3, 0]], speed=1.5, start=1.0).pose(0.0)[0] == pytest.approx(1.5)


@pytest.mark.parametrize("loop", [False, True])
def test_nothing_jumps(loop):
    """Every part moves at no more than the swinging foot's speed plus the turn, also from one round to the next."""
    p = Person("p", [[0, 0], [3.1, 0], [3.1, 2.3]], speed=1.0, loop=loop, height=1.6)
    dt = 1e-3
    pose = p.pose(np.arange(0.0, 2.2 * p.period, dt))
    for part in PARTS:
        cx, cy, _ = p.part_center(part, pose)
        assert np.hypot(np.diff(cx), np.diff(cy)).max() < 2.05 * dt, part.name


def test_the_standing_foot_does_not_slide():
    p = Person("p", [[0, 0], [12, 0]], speed=1.0)
    shins = [part for part in PARTS if part.name.startswith("shin")]
    x = np.array([p.part_center(part, p.pose(np.arange(0.0, 11.9, 0.01)))[0] for part in shins])
    speed = np.diff(x, axis=1) / 0.01
    still = np.abs(speed) < 1e-6
    assert (still.sum(0) >= 1).mean() > 0.95                     # a foot on the floor (except the samples at a change)
    assert still.mean(1) == pytest.approx([0.5, 0.5], abs=0.05)


def test_box_and_mujoco_agree_on_walking_people(office):
    """Random rays at random times, aimed at the people from every side (feet and gaps between the legs included)."""
    rng = np.random.default_rng(4)
    n = 4000
    t = rng.uniform(0.0, 300.0, n)
    target = np.empty((n, 3))
    for i, person in enumerate(office.people):
        mine = np.arange(n) % len(office.people) == i
        x, y, _, _ = person.pose(t[mine])
        target[mine] = np.column_stack([x, y, rng.uniform(0.02, 1.9, mine.sum())])
    target[:, :2] += rng.uniform(-0.4, 0.4, (n, 2))
    a = rng.uniform(-np.pi, np.pi, n)
    o = target + np.column_stack([1.5 * np.cos(a), 1.5 * np.sin(a), rng.uniform(-0.5, 0.5, n)])
    keep = np.array([not office.collides(p, 1e-6) for p in o])   # not from inside a wall, floor, ceiling ...
    for person in office.people:                                 # ... or person: the casters differ there
        x, y, _, _ = person.pose(t)
        keep &= np.hypot(o[:, 0] - x, o[:, 1] - y) > 0.5
    o, target, t = o[keep], target[keep], t[keep]
    d = target - o
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    ra, ca, ia = BoxCaster(office).cast(o, d, 0.1, 40.0, t)
    rb, cb, ib = MujocoCaster(office).cast(o, d, 0.1, 40.0, t)
    on_people = ia >= len(office.boxes)
    assert len(set(ia[on_people])) == len(office.people) * len(PARTS)     # every part of everybody was hit
    assert on_people.sum() > 1000
    on_people |= ib >= len(office.boxes)
    assert np.array_equal(ia[on_people], ib[on_people])          # (walls that touch share faces: either index is right)
    both = np.isfinite(ra)
    assert np.array_equal(both, np.isfinite(rb))
    # across the surface: the MJCF has 6 decimals, which a grazing ray turns into a larger difference in range
    assert (np.abs(ra[both] - rb[both]) * ca[both]).max() < 1e-6
    assert np.abs(ca[both] - cb[both]).max() < 1e-6


def test_every_point_sees_the_person_at_its_own_time():
    """Rays along +x at chest height, a person coming towards the sensor at 2 m/s: the range falls by 2 m/s within
    the scan, on the clock that starts at tick 0."""
    scene = scene_with({"path": [[5, 0], [-5, 0]], "speed": 2.0, "reflectivity": 0.6})
    start = 10**12
    h = fill_history(lambda t: const_kin([0, 0, 1.2]), 0.3, start)
    lidar = LidarModel(BoxCaster(scene), FixedPattern(), reflectivity=ReflectivityModel.from_scene(scene))
    scan = lidar.scan(h, start + 100_000_000, 0)
    t = 0.1 + np.arange(9600) / 200_000
    torso_front = next(p for p in PARTS if p.name == "torso").half[0]
    assert np.allclose(scan.xyz[:, 0], 5.0 - 2.0 * t - torso_front, atol=2e-6)
    assert set(scan.intensity.tolist()) == {90}                  # 150 * 0.6, head-on


def test_camera_draws_the_people_where_they_are(gl):  # noqa: F811
    """Walking from left to right in front of the camera, the person's silhouette is where the pinhole model has it."""
    scene = scene_with({"path": [[3, 2], [3, -2]], "speed": 1.0, "color": [0.9, 0.0, 0.0]},
                       colors={"wall": [0.5, 0.5, 0.5]})     # a scene with colours is lit evenly
    cfg = CameraConfig(width=160, height=120)
    h = history_from(lambda t: (np.array([0.0, 0.0, 1.0]), np.eye(3)), 4.0)
    cam = CameraRenderer(scene, cfg)
    cam.open()
    try:
        for t in (1.0, 2.0, 3.0):
            img = cam.render(h, int(t * 1e9)).astype(int)
            cols = np.nonzero((img[..., 0] > 60) & (img[..., 1] < 30) & (img[..., 2] < 30))[1]
            assert len(cols) > 100
            y = 2.0 - t                                          # left is +y and has the small columns
            expected = cfg.width / 2 - cfg.focal_px * y / 3.0
            assert (cols.min() + cols.max() + 1) / 2 == pytest.approx(expected, abs=4.0)
    finally:
        cam.close()


def test_office_routes_are_clear_of_the_furniture_and_of_the_scripted_sensor(office):
    assert len(office.people) == 5
    tr = load_trajectory(ROOT / "trajectories" / "office_loop.yaml")
    ts = np.arange(0.0, tr.total_duration, 0.05)
    sensor = np.array([tr.step(t, 0.0).p[:2] for t in ts])
    for p in office.people:
        x, y, _, _ = p.pose(np.arange(0.0, p.period, 0.1))
        assert not [q for q in zip(x, y) for z in (0.35, 0.8, 1.3) if office.collides((*q, z), 0.3)], p.name
        x, y, _, _ = p.pose(ts)
        assert np.hypot(x - sensor[:, 0], y - sensor[:, 1]).min() > 1.0, p.name


@pytest.mark.parametrize("caster_cls", [BoxCaster, MujocoCaster])
def test_hidden_people_are_not_hit_and_come_back_where_they_would_have_been(caster_cls):
    scene = scene_with({"path": [[5, 0], [-5, 0]], "speed": 2.0})
    caster = caster_cls(scene)

    def distance(t):
        return caster.cast(np.array([[0.0, 0.0, 1.2]]), np.array([[1.0, 0.0, 0.0]]), 0.1, 40.0, t)[0][0]

    assert distance(0.5) == pytest.approx(5.0 - 1.0 - 0.12)      # the torso's front
    scene.people_shown = False
    assert distance(0.5) == distance(1.0) == pytest.approx(5.9)  # the wall behind
    scene.people_shown = True
    assert distance(1.0) == pytest.approx(5.0 - 2.0 - 0.12)      # walked on meanwhile


def test_the_camera_does_not_see_hidden_people(gl):  # noqa: F811
    person = {"path": [[3, 1], [3, -1]]}
    h = history_from(lambda t: (np.array([0.0, 0.0, 1.0]), np.eye(3)), 0.5)
    images = {}
    for name, scene in (("hidden", scene_with(person)), ("empty", scene_with())):
        cam = CameraRenderer(scene, CameraConfig(width=160, height=120))
        cam.open()
        try:
            if name == "hidden":
                assert (cam.render(h, 0) != cam.render(h, 400_000_000)).any()     # seen walking
                scene.people_shown = False
            images[name] = cam.render(h, 0)
        finally:
            cam.close()
    assert np.array_equal(images["hidden"], images["empty"])


def test_the_no_people_option_starts_with_them_hidden():
    for people in (True, False):
        s = Simulation(SimOptions(scene=str(ROOT / "scenes" / "office.yaml"), headless=True, port=0, host="127.0.0.1",
                                  trajectory=str(ROOT / "trajectories" / "office_loop.yaml"), people=people))
        assert len(s.scene.people) == 5 and s.scene.people_shown == people     # still there for the P key
        s.stop()


def test_p_in_the_viewer_hides_and_shows_the_people(monkeypatch, capsys):
    """The key callback that `run_viewer` gives MuJoCo, with and without keyboard flight; a held key switches once."""
    clock = [100.0]
    monkeypatch.setattr(viewer.time, "perf_counter", lambda: clock[0])
    engine = SimpleNamespace(latest_t_ns=12_300_000_000, cfg=SimpleNamespace(start_ns=0))
    callback = {}

    def fake_launch(model, data, key_callback, **kwargs):
        callback["on_key"] = key_callback
        raise InterruptedError                                   # as far as this test needs the viewer

    monkeypatch.setattr(mujoco.viewer, "launch_passive", fake_launch)
    scene = scene_with({"path": [[5, 0], [-5, 0]]})
    flight = viewer.KeyboardControl(GameController((0, 0, 1.0), 0.0))
    for keyboard in (None, flight):
        with pytest.raises(InterruptedError):
            viewer.run_viewer(scene, engine, keyboard, None)
        for held in range(4):                                    # the press, then the OS key repeats
            callback["on_key"](viewer.K_P)
            assert not scene.people_shown
            clock[0] += 0.5 if held == 0 else 0.03
        clock[0] += 2.0
        callback["on_key"](viewer.K_P)
        assert scene.people_shown
        clock[0] += 2.0
        callback["on_key"](viewer.K_UP)                          # the other keys still fly, if anybody does
    assert flight.controller.command.forward == 1.0
    assert "people hidden from 12.3 s" in capsys.readouterr().out


def test_invalid_people():
    for bad in ({"path": [[0, 0]]}, {"path": [[0, 0], [0, 0]]}, {"path": [[0, 0, 0], [1, 0, 0]]},
                {"path": [[0, 0], [1, 0]], "speed": 0}, {"path": [[0, 0], [1, 0]], "height": -1},
                {"path": [[0, 0], [1, 0]], "color": [2, 0, 0]}, {"path": [[0, 0], [1, 0]], "reflectivity": 2}):
        with pytest.raises(ValueError):
            scene_with(bad)
