"""The simulated camera: projection, timing, determinism, and the CameraService end to end.

Tests that render need an OpenGL context and skip without one; the engine and stream tests use a fake renderer and
never need it. Images are small (160x120) to keep the time down.
"""

import io
import os
import threading
from pathlib import Path

import grpc
import numpy as np
import pytest
import yaml
from PIL import Image

from msim import _proto, camera, cli
from msim.app import SimOptions, Simulation
from msim.camera import CameraConfig, CameraFrame, CameraRenderer, encode_jpeg
from msim.check import run_check
from msim.engine import EngineConfig, SimEngine
from msim.errors import StartupError
from msim.geometry import quat_from_rot, rot_from_yaw_pitch
from msim.history import PoseHistory
from msim.motion import load_trajectory
from msim.recorder import iter_pbscan
from msim.scene import Box, Scene
from msim.sensors import ImuModel
from msim.streams import CAMERA_LIMITS, SensorHub, SensorServer, resolve_queue_size
import camera_pb2
import camera_pb2_grpc

ROOT = Path(__file__).resolve().parents[1]
SMALL = dict(width=160, height=120, fovy_deg=60.0)

# The optical frame (x right, y down, z forward) in the sensor frame (x forward, y left, z up), written out by hand
# from the documented convention so that the test does not depend on the module's own matrix.
R_SENSOR_OPTICAL = np.array([[0.0, 0.0, 1.0],
                             [-1.0, 0.0, 0.0],
                             [0.0, -1.0, 0.0]])


@pytest.fixture(scope="module")
def gl():
    """Skip the module's rendering tests when no OpenGL context can be made (on this thread)."""
    r = CameraRenderer(Scene("probe", [Box("b", (2, 0, 1), (0.5, 0.5, 0.5), kind="obstacle")]), CameraConfig(**SMALL))
    try:
        r.open()
    except RuntimeError as e:
        pytest.skip(f"no OpenGL context for MuJoCo's offscreen renderer: {e}")
    r.close()


def history_from(pose, seconds: float) -> PoseHistory:
    """1 kHz history of `pose(t_s) -> (p, R)` from t = 0."""
    n = int(seconds * 1000) + 1
    h = PoseHistory(0, n)
    z = np.zeros(3)
    for k in range(n):
        p, R = pose(k * 1e-3)
        h.append(p, quat_from_rot(R), z, z, z)
    return h


def corners(box: Box) -> np.ndarray:
    c, s = np.cos(box.yaw), np.sin(box.yaw)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    signs = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
    return np.array(box.center) + (signs * np.array(box.half)) @ Rz.T


def predicted_extent(box: Box, p_sensor, R_sensor, cfg: CameraConfig) -> tuple[float, float, float, float]:
    """Pixel-edge extent (umin, umax, vmin, vmax) of the box's silhouette, from the documented model alone."""
    from msim.geometry import rot_from_yaw_pitch as rfyp
    r_mount = rfyp(np.radians(cfg.yaw_deg), np.radians(cfg.pitch_deg), np.radians(cfg.roll_deg))
    r_world_optical = R_sensor @ r_mount @ R_SENSOR_OPTICAL
    p_cam = p_sensor + R_sensor @ np.array(cfg.position)
    x = (corners(box) - p_cam) @ r_world_optical        # rows: R^T (X - p)
    assert (x[:, 2] > 0.1).all(), "the test box must be in front of the camera"
    f = 0.5 * cfg.height / np.tan(np.radians(cfg.fovy_deg) / 2)
    u = f * x[:, 0] / x[:, 2] + cfg.width / 2
    v = f * x[:, 1] / x[:, 2] + cfg.height / 2
    return u.min(), u.max(), v.min(), v.max()


def project(cfg: CameraConfig, p_optical: np.ndarray) -> np.ndarray:
    """Pixel (u, v), pixel-edge convention, of points (N, 3) in the optical frame, with `cfg`'s intrinsics."""
    cx, cy = cfg.principal_point
    f = cfg.focal_px
    return np.stack([f * p_optical[:, 0] / p_optical[:, 2] + cx, f * p_optical[:, 1] / p_optical[:, 2] + cy], axis=1)


def mask_extent(mask: np.ndarray) -> tuple[int, int, int, int]:
    rows, cols = np.nonzero(mask)
    assert len(rows), "colour not found in the image"
    return cols.min(), cols.max(), rows.min(), rows.max()


def colour_masks(img: np.ndarray) -> dict[str, np.ndarray]:
    r, g, b = (img[..., i].astype(int) for i in range(3))
    return {"red": (r > 80) & (g < 40) & (b < 40), "blue": (b > 80) & (r < 40) & (g < 40)}


def assert_extent_matches(img: np.ndarray, boxes: dict[str, Box], p, R, cfg: CameraConfig, tol: float = 1.0) -> float:
    """Every box's silhouette lies where the documented intrinsics put it; returns the largest error in pixels."""
    worst = 0.0
    for name, mask in colour_masks(img).items():
        umin, umax, vmin, vmax = predicted_extent(boxes[name], p, R, cfg)
        assert umin > 2 and vmin > 2 and umax < cfg.width - 2 and vmax < cfg.height - 2, f"{name} is clipped"
        # pixel i is drawn when its centre i + 0.5 lies inside the extent
        want = (np.ceil(umin - 0.5), np.floor(umax - 0.5), np.ceil(vmin - 0.5), np.floor(vmax - 0.5))
        got = mask_extent(mask)
        worst = max(worst, *(abs(a - b) for a, b in zip(got, want)))
    assert worst <= tol, f"silhouette off by {worst} px"
    return worst


BOXES = {"red": Box("red", (3.0, 0.4, 1.0), (0.4, 0.3, 0.5), 0.0, "obstacle", color=(1.0, 0.0, 0.0)),
         "blue": Box("blue", (3.5, -0.45, 1.3), (0.3, 0.25, 0.3), 0.45, "obstacle", color=(0.0, 0.0, 1.0))}
TEST_SCENE = Scene("camera_test", list(BOXES.values()), start_position=(0.0, 0.0, 1.0))


# ---------------- configuration ------------------------------------------

def test_defaults_and_intrinsics():
    cfg = CameraConfig()
    assert (cfg.width, cfg.height, cfg.fovy_deg, cfg.rate_hz) == (640, 480, 60.0, 10.0)
    assert cfg.period_ns == 100_000_000
    assert cfg.focal_px == pytest.approx(240 / np.tan(np.radians(30)))
    assert cfg.principal_point == (320.0, 240.0)
    # a point on the optical axis lands on the principal point; one at the vertical half angle on the image edge
    uv = project(cfg, np.array([[0.0, 0.0, 2.0], [0.0, 2.0 * np.tan(np.radians(30)), 2.0]]))
    assert np.allclose(uv, [[320, 240], [320, 480]])
    # mounted level the camera looks along sensor +x with the image's right on sensor -y and its top on sensor +z
    R = cfg.rotation_sensor_optical()
    assert np.allclose(R @ [0, 0, 1], [1, 0, 0]) and np.allclose(R @ [1, 0, 0], [0, -1, 0])
    assert np.allclose(R @ [0, 1, 0], [0, 0, -1])


@pytest.mark.parametrize("kw", [dict(width=1), dict(height=0), dict(width=9000), dict(fovy_deg=0.0),
                                dict(fovy_deg=180.0), dict(fovy_deg=float("nan")), dict(rate_hz=0.0),
                                dict(rate_hz=-1.0), dict(rate_hz=5000.0), dict(position=(0.0, float("inf"), 0.0)),
                                dict(position=(50.0, 0.0, 0.0)), dict(yaw_deg=float("nan"))])
def test_nonsense_values_are_rejected(kw):
    with pytest.raises(ValueError):
        CameraConfig(**kw)


def test_pitch_up_looks_up():
    R = CameraConfig(pitch_deg=30.0).rotation_sensor_optical()
    axis = R @ [0, 0, 1]
    assert axis[2] == pytest.approx(0.5) and axis[0] > 0       # up and forward


# ---------------- rendering ----------------------------------------------

def test_projection_matches_the_documented_intrinsics(gl):
    """Mounted with an offset and a tilt on a sensor that moves and turns: the boxes land where the model says."""
    cfg = CameraConfig(**SMALL, position=(0.15, 0.05, 0.2), yaw_deg=6.0, pitch_deg=-9.0, roll_deg=12.0)

    def pose(t):
        return np.array([-0.3 + 0.4 * t, 0.2 * t, 1.0 + 0.1 * t]), rot_from_yaw_pitch(0.05 + 0.2 * t, 0.05, 0.04 * t)

    h = history_from(pose, 0.5)
    r = CameraRenderer(TEST_SCENE, cfg)
    r.open()
    try:
        for t_ns in (0, 123_456_789, 400_000_000):     # includes an instant between two history ticks
            p, R = pose(t_ns * 1e-9)
            assert_extent_matches(r.render(h, t_ns), BOXES, p, R, cfg)
    finally:
        r.close()


def test_image_roll_is_the_documented_one(gl):
    """Roll 90 degrees turns the image a quarter turn: a box that was left of centre is then above it (or below)."""
    h = history_from(lambda t: (np.array([0.0, 0.0, 1.0]), np.eye(3)), 0.01)
    box = Box("red", (3.0, 0.8, 1.0), (0.2, 0.2, 0.2), 0.0, "obstacle", color=(1.0, 0.0, 0.0))    # on the sensor's left
    r = CameraRenderer(Scene("t", [box]), CameraConfig(**SMALL, roll_deg=90.0))
    r.open()
    try:
        rows, cols = np.nonzero(colour_masks(r.render(h, 0))["red"])
    finally:
        r.close()
    # level, the sensor's left is the image's left; a right-hand roll of 90 degrees about the viewing axis turns the
    # image's down direction into the sensor's left, so the box is now below the centre, 0.8 m / 3 m off the axis
    cfg = CameraConfig(**SMALL)
    assert abs(cols.mean() - 80) < 1.5 and abs(rows.mean() - (60 + cfg.focal_px * 0.8 / 3.0)) < 1.5


def test_no_sensor_marker_in_the_image(gl):
    """The marker geoms are never drawn: not in front of a camera mounted behind them, not at the start pose."""
    wall = Box("wall", (6.0, 0.0, 1.0), (0.1, 5.0, 3.0), 0.0, "obstacle", color=(0.2, 0.7, 0.2))
    scene = Scene("t", [wall], start_position=(0.0, 0.0, 1.0))
    h_front = history_from(lambda t: (np.array([0.0, 0.0, 1.0]), np.eye(3)), 0.01)
    h_away = history_from(lambda t: (np.array([-3.0, 0.0, 1.0]), np.eye(3)), 0.01)   # the start pose is ahead of it
    markers = lambda img: ((img[..., 0] > 100) & (img[..., 2] < 60)).sum()           # red body, yellow nose; the wall is green

    # (camera, history, pixels the marker covers when it is NOT hidden: large close up, small from 3 m)
    for cfg, h, shown in ((CameraConfig(**SMALL, position=(-0.3, 0.0, 0.0)), h_front, 50),
                          (CameraConfig(**SMALL), h_away, 5)):
        r = CameraRenderer(scene, cfg)
        r.open()
        try:
            assert markers(r.render(h, 0)) == 0
            # the check can see them: put the geoms back in a drawn group and they show
            import mujoco
            for name in ("sensor_body", "sensor_nose"):
                r._model.geom_group[mujoco.mj_name2id(r._model, mujoco.mjtObj.mjOBJ_GEOM, name)] = 0
            assert markers(r.render(h, 0)) > shown
        finally:
            r.close()


def test_larger_than_the_mjcf_offscreen_buffer(gl):
    cfg = CameraConfig(width=1600, height=900)
    r = CameraRenderer(TEST_SCENE, cfg)
    r.open()
    try:
        img = r.render(history_from(lambda t: (np.array([0.0, 0.0, 1.0]), np.eye(3)), 0.01), 0)
    finally:
        r.close()
    assert img.shape == (900, 1600, 3) and img.max() > 0


def test_a_failing_context_gives_a_clear_message(monkeypatch):
    import mujoco

    def broken(*a, **k):
        raise mujoco.FatalError("could not initialize GLFW")
    monkeypatch.setattr(mujoco, "Renderer", broken)
    with pytest.raises(RuntimeError, match="cannot create an offscreen OpenGL context"):
        CameraRenderer(TEST_SCENE, CameraConfig(**SMALL)).open()


# ---------------- engine --------------------------------------------------

class FakeRenderer:
    """Stands in for CameraRenderer: records what the engine asks for, draws nothing."""

    def __init__(self, cfg: CameraConfig) -> None:
        self.cfg = cfg
        self.rendered: list[int] = []
        self.thread: set[str] = set()

    def open(self) -> None:
        self.thread.add(threading.current_thread().name)

    def render(self, history, t_ns):
        self.thread.add(threading.current_thread().name)
        self.rendered.append(t_ns)
        return np.zeros((self.cfg.height, self.cfg.width, 3), np.uint8)

    def close(self) -> None:
        self.thread.add(threading.current_thread().name)


@pytest.fixture()
def traj(tmp_path):
    p = tmp_path / "t.yaml"
    p.write_text(yaml.safe_dump({"speed": 1.0, "lead_in": 0.3, "lead_out": 0.3, "waypoints": [
        {"p": [-0.5, -0.5, 1.0], "yaw_deg": 0}, {"p": [0.5, 0.0, 1.0]}]}))
    return str(p)


def run_engine(traj, camera, *, wanted=True, imu=True) -> SimEngine:
    e = SimEngine(load_trajectory(traj), None, ImuModel(), EngineConfig(speed=0.0), camera)
    if wanted is not None:
        e.camera_wanted = (lambda: wanted) if isinstance(wanted, bool) else wanted
    e.start_thread().join(30)
    assert e.done.is_set()
    return e


def test_frames_are_on_the_nanosecond_grid_in_order_with_the_imu(traj):
    cam = FakeRenderer(CameraConfig(**SMALL, rate_hz=20.0))
    e = SimEngine(load_trajectory(traj), None, ImuModel(), EngineConfig(speed=0.0), cam)
    order = []
    e.imu_sinks.append(lambda s: order.append(("imu", s.t_ns)))
    e.camera_sinks.append(lambda f: order.append(("cam", f.t_ns)))
    e.start_thread().join(30)
    cams = [t for k, t in order if k == "cam"]
    assert len(cams) > 10
    start = e.cfg.start_ns
    assert cams == [start + cam.cfg.phase_ns + i * 50_000_000 for i in range(len(cams))]
    assert (cams[0] - start) % 48_000_000 != 0 and (cams[0] - start - 1_300_000) % 5_000_000 != 0   # not locked
    times = [t for _, t in order]
    assert times == sorted(times)                                   # one timeline for both sensors


def test_a_frame_is_numbered_only_when_someone_wants_it(traj):
    cam = FakeRenderer(CameraConfig(**SMALL, rate_hz=20.0))
    calls = [0]

    def wanted() -> bool:
        calls[0] += 1
        return calls[0] % 3 != 0                                   # every third frame has no consumer

    e = SimEngine(load_trajectory(traj), None, ImuModel(), EngineConfig(speed=0.0), cam)
    e.camera_wanted = wanted
    seqs, stamps = [], []
    e.camera_sinks.append(lambda f: (seqs.append(f.seq), stamps.append(f.t_ns)))
    e.start_thread().join(30)
    assert seqs == list(range(len(seqs))) and len(seqs) > 8        # consecutive: skipped frames take no number
    assert len(cam.rendered) == len(seqs) and cam.rendered == stamps
    assert np.diff(stamps).min() >= 50_000_000 and np.diff(stamps).max() == 100_000_000   # the unwanted ones are gaps


def test_no_consumer_no_render(traj):
    cam = FakeRenderer(CameraConfig(**SMALL))
    e = SimEngine(load_trajectory(traj), None, ImuModel(), EngineConfig(speed=0.0), cam)   # no sinks at all
    e.start_thread().join(30)
    assert cam.rendered == []


def test_the_renderer_lives_on_the_engine_thread(traj):
    cam = FakeRenderer(CameraConfig(**SMALL))
    e = SimEngine(load_trajectory(traj), None, ImuModel(), EngineConfig(speed=0.0), cam)
    e.camera_sinks.append(lambda f: None)
    e.start_thread().join(30)
    assert cam.thread == {"msim-engine"}


def test_engine_reports_a_camera_that_cannot_open(traj):
    class Broken(FakeRenderer):
        def open(self):
            raise RuntimeError("no GL here")

    e = SimEngine(load_trajectory(traj), None, ImuModel(), EngineConfig(speed=0.0), Broken(CameraConfig(**SMALL)))
    e.start_thread().join(10)
    assert e.ready.is_set() and e.done.is_set() and str(e.error) == "no GL here"


def render_run(traj, cfg: CameraConfig) -> tuple[list[CameraFrame], list[tuple]]:
    """Run the engine with a real renderer; per frame also the pose at the frame's timestamp."""
    e = SimEngine(load_trajectory(traj), None, ImuModel(), EngineConfig(speed=0.0), CameraRenderer(TEST_SCENE, cfg))
    frames, poses = [], []

    def sink(f: CameraFrame) -> None:
        s = e.history.sample(f.t_ns)
        frames.append(f)
        poses.append((s.p[0], s.R[0]))
    e.camera_sinks.append(sink)
    e.start_thread().join(60)
    assert e.error is None
    return frames, poses


@pytest.fixture()
def moving(tmp_path):
    p = tmp_path / "m.yaml"
    p.write_text(yaml.safe_dump({"speed": 1.5, "lead_in": 0.2, "lead_out": 0.2, "waypoints": [
        {"p": [-0.3, 0.0, 1.0], "yaw_deg": -4}, {"p": [0.3, 0.2, 1.1], "yaw_deg": 5, "pitch_deg": 3}]}))
    return str(p)


def test_the_frames_timestamp_and_pose_agree(gl, moving):
    """What is in the image is where the pose AT THE FRAME'S TIMESTAMP puts it, not the pose of a nearby instant."""
    cfg = CameraConfig(**SMALL, rate_hz=25.0, position=(0.1, 0.0, 0.1), yaw_deg=3.0)
    frames, poses = render_run(moving, cfg)
    assert len(frames) >= 8
    for f, (p, R) in zip(frames, poses):
        assert_extent_matches(f.rgb, BOXES, p, R, cfg)
    # the check can tell: a pose 0.15 m to the side (the sensor moves 1.5 m/s, so 100 ms) is clearly wrong
    f, (p, R) = frames[len(frames) // 2], poses[len(frames) // 2]
    with pytest.raises(AssertionError):
        assert_extent_matches(f.rgb, BOXES, p + np.array([0.0, 0.15, 0.0]), R, cfg)


def test_same_run_twice_gives_identical_jpegs(gl, moving):
    cfg = CameraConfig(**SMALL, rate_hz=25.0)
    a = [encode_jpeg(f.rgb) for f in render_run(moving, cfg)[0]]
    b = [encode_jpeg(f.rgb) for f in render_run(moving, cfg)[0]]
    assert len(a) >= 8 and a == b
    assert len(set(a)) > 1                                          # and the images do change as the sensor moves


# ---------------- streams -------------------------------------------------

def rgb_frame(seq: int, t_ns: int = 0, size=(32, 24)) -> CameraFrame:
    rng = np.random.default_rng(seq)
    return CameraFrame(t_ns or 1000 + seq, seq, rng.integers(0, 255, (size[1], size[0], 3), dtype=np.uint8))


@pytest.fixture()
def server():
    servers = []

    def make(with_camera: bool, block: bool = False):
        hub = SensorHub(block, with_camera=with_camera)
        srv = SensorServer(hub, "127.0.0.1:0")
        srv.start()
        servers.append(srv)
        return hub, camera_pb2_grpc.CameraServiceStub(grpc.insecure_channel(f"127.0.0.1:{srv.port}"))
    yield make
    for s in servers:
        s.stop(0.1)


def test_camera_queue_limits_match_the_real_server():
    assert (CAMERA_LIMITS.default, CAMERA_LIMITS.cap) == (1, 8)
    assert resolve_queue_size(0, CAMERA_LIMITS) == 1
    assert resolve_queue_size(5, CAMERA_LIMITS) == 5
    assert resolve_queue_size(100, CAMERA_LIMITS) == 8


def test_unavailable_when_there_is_no_camera(server):
    _, stub = server(False)
    with pytest.raises(grpc.RpcError) as e:
        next(iter(stub.getCameraFrame(camera_pb2.CameraStreamRequest())))
    assert e.value.code() == grpc.StatusCode.UNAVAILABLE and "not available" in e.value.details()


def read_in_thread(call, out: list, n: int) -> threading.Thread:
    """Collect `n` replies of a stream into `out`, then cancel it."""
    def run():
        try:
            for m in call:
                out.append(m)
                if len(out) == n:
                    call.cancel()
                    return
        except grpc.RpcError as e:
            assert e.code() == grpc.StatusCode.CANCELLED
    t = threading.Thread(target=run, daemon=True)
    t.start()
    return t


def wait_for(cond, timeout=5.0):
    import time
    t0 = time.time()
    while not cond():
        assert time.time() - t0 < timeout
        time.sleep(0.01)


def test_mjpeg_fields_and_sequence(server):
    hub, stub = server(True)
    call = stub.getCameraFrame(camera_pb2.CameraStreamRequest(max_queued_samples=8))
    got = []
    t = read_in_thread(call, got, 3)
    wait_for(lambda: hub.camera_wanted())
    for i in range(3):
        hub.on_camera(rgb_frame(i))
    t.join(5)
    assert [m.header.sequence_number for m in got] == [0, 1, 2]
    m = got[0]
    assert (m.width, m.height, m.encoding, m.header.timestamp) == (32, 24, camera_pb2.MJPEG, 1000)
    im = Image.open(io.BytesIO(m.image_data))
    assert im.format == "JPEG" and im.size == (32, 24) and im.quantization[0][0] == 5     # quality 85
    assert m.image_data == encode_jpeg(rgb_frame(0).rgb, 85)


def test_a_slow_client_loses_the_oldest_frames():
    hub = SensorHub(block=False, with_camera=True)
    sub = hub.camera.subscribe(0)                                    # the default queue: 1
    for i in range(6):
        hub.on_camera(rgb_frame(i))
    assert sub.get(0.1).seq == 5 and sub.get(0.01) is None and sub.dropped == 5   # the newest one is what is left
    deep = hub.camera.subscribe(100)                                  # capped at 8
    for i in range(12):
        hub.on_camera(rgb_frame(i))
    assert [deep.get(0.1).seq for _ in range(8)] == list(range(4, 12))


def test_at_most_eight_clients(server):
    hub, stub = server(True)
    calls = [stub.getCameraFrame(camera_pb2.CameraStreamRequest()) for _ in range(8)]
    wait_for(lambda: hub.camera.subscribers() == 8)
    with pytest.raises(grpc.RpcError) as e:
        next(iter(stub.getCameraFrame(camera_pb2.CameraStreamRequest())))
    assert e.value.code() == grpc.StatusCode.RESOURCE_EXHAUSTED
    for c in calls:
        c.cancel()


def test_one_encode_per_frame_for_any_number_of_clients(server, monkeypatch):
    hub, stub = server(True)
    n = [0]
    real = camera.encode_jpeg
    monkeypatch.setattr(camera, "encode_jpeg", lambda *a, **k: (n.__setitem__(0, n[0] + 1), real(*a, **k))[1])
    calls = [stub.getCameraFrame(camera_pb2.CameraStreamRequest(max_queued_samples=4)) for _ in range(3)]
    got = [[] for _ in calls]
    threads = [read_in_thread(c, g, 2) for c, g in zip(calls, got)]
    wait_for(lambda: hub.camera.subscribers() == 3)
    hub.on_camera(rgb_frame(0))
    hub.on_camera(rgb_frame(1))
    for t in threads:
        t.join(5)
    assert [len(g) for g in got] == [2, 2, 2] and n[0] == 2


def test_the_wait_for_clients_gate_ignores_the_camera(server):
    hub, _ = server(True)
    hub.imu.subscribe(1)
    hub.lidar.subscribe(1)
    abort = threading.Event()
    done = threading.Thread(target=hub.wait_for_clients, args=(abort,))
    done.start()
    done.join(2)
    assert not done.is_alive()                                      # returned without a camera client
    abort.set()


# ---------------- end to end ----------------------------------------------

def make(traj, tmp_path, tag, camera=None, **kw):
    return Simulation(SimOptions(scene=str(ROOT / "scenes" / "single_room.yaml"), trajectory=traj, headless=True, port=0,
                                 host="127.0.0.1", speed=0.0, exit_when_done=True, camera=camera,
                                 gt_log=str(tmp_path / f"gt_{tag}.csv"), record=str(tmp_path / f"rec_{tag}.pbscan"), **kw))


def test_camera_on_changes_nothing_else_and_streams_end_to_end(gl, traj, tmp_path):
    outs, reports = {}, {}
    for tag, cam in (("off", None), ("on", CameraConfig(**SMALL))):
        sim = make(traj, tmp_path, tag, cam)
        sim.start()
        reports[tag] = run_check(f"127.0.0.1:{sim.port}", seconds=60)
        assert sim.engine.done.wait(30)
        sim.stop()
        outs[tag] = ((tmp_path / f"gt_{tag}.csv").read_bytes(), without_camera(tmp_path / f"rec_{tag}.pbscan"))
        assert not [t for t in threading.enumerate() if t.name == "msim-engine"]
    assert outs["on"] == outs["off"]                                # scans, IMU and ground truth: byte-identical

    off, on = reports["off"], reports["on"]
    assert not off.camera_available and "not available" in off.format() and off.camera_ok()
    c = on.camera
    assert on.camera_available and c.error == "" and c.ended_cleanly
    assert c.count == pytest.approx((on.imu.last_ns - on.imu.first_ns) / 100_000_000, abs=3)
    assert set(c.dts) == {100_000_000} and c.gaps == 0 and c.non_monotonic == 0
    assert on.camera_sizes == {(160, 120)} and on.camera_encodings == {"MJPEG"} and on.camera_decode_errors == 0
    assert on.camera_ok() and "Camera: " in on.format()


def test_serve_cli_rejects_nonsense_and_orphan_options(capsys):
    from msim.cli import main
    for argv, text in ((["--camera", "--camera-fovy", "200"], "fovy"), (["--camera", "--camera-rate", "0"], "rate"),
                       (["--camera-fovy", "70"], "without --camera"), (["--camera", "--camera-size", "640"], "WIDTHxHEIGHT")):
        with pytest.raises(SystemExit) as e:
            main(["serve", "--scene", "x.yaml", "--headless", *argv])
        assert e.value.code == 2 and text in capsys.readouterr().err


# ---------------- recording -----------------------------------------------

def framed_entries(path) -> list[bytes]:
    """The raw frames of a .pbscan: size prefix and payload together."""
    data, out, i = Path(path).read_bytes(), [], 0
    while i < len(data):
        n = 8 + int.from_bytes(data[i:i + 8], "little")
        out.append(data[i:i + n])
        i += n
    return out


def without_camera(path) -> bytes:
    """The recording with its camera entries taken out."""
    return b"".join(raw for raw, e in zip(framed_entries(path), iter_pbscan(path)) if e.WhichOneof("entry") != "camera")


def test_recording_holds_every_frame_in_order_without_any_camera_client(gl, traj, tmp_path, monkeypatch):
    encodes = [0]
    real = camera.encode_jpeg
    monkeypatch.setattr(camera, "encode_jpeg", lambda *a, **k: (encodes.__setitem__(0, encodes[0] + 1), real(*a, **k))[1])
    files = {}
    for tag, cam in (("off", None), ("on", CameraConfig(**SMALL))):
        sim = make(traj, tmp_path, tag, cam, wait_for_clients=False)
        sim.start()
        assert sim.engine.done.wait(30)
        sim.stop()
        files[tag] = tmp_path / f"rec_{tag}.pbscan"

    # the camera entries taken out, the file is the one made without the camera, byte for byte
    assert without_camera(files["on"]) == files["off"].read_bytes()

    frames = [e.camera for e in iter_pbscan(files["on"]) if e.WhichOneof("entry") == "camera"]
    assert len(frames) > 10 and encodes[0] == len(frames)
    assert [f.header.sequence_number for f in frames] == list(range(len(frames)))
    start = EngineConfig().start_ns
    assert [f.header.timestamp for f in frames] == [start + 7_300_000 + i * 100_000_000 for i in range(len(frames))]
    assert all((f.width, f.height, f.encoding) == (160, 120, camera_pb2.MJPEG) for f in frames)
    assert Image.open(io.BytesIO(frames[0].image_data)).size == (160, 120)

    # timestamp order with the other streams: IMU at its stamp, a scan when its last point is in
    due = []
    for e in iter_pbscan(files["on"]):
        kind = e.WhichOneof("entry")
        due.append(getattr(e, kind).header.timestamp + (47_995_000 if kind == "scan" else 0))
    assert due == sorted(due)


def test_recorded_jpegs_are_the_bytes_a_client_got(gl, traj, tmp_path, monkeypatch):
    encodes = [0]
    real = camera.encode_jpeg
    monkeypatch.setattr(camera, "encode_jpeg", lambda *a, **k: (encodes.__setitem__(0, encodes[0] + 1), real(*a, **k))[1])
    sim = make(traj, tmp_path, "c", CameraConfig(**SMALL), wait_for_clients=True)
    channel = grpc.insecure_channel(f"127.0.0.1:{sim.port}")
    sim.start()
    got = []
    call = camera_pb2_grpc.CameraServiceStub(channel).getCameraFrame(
        camera_pb2.CameraStreamRequest(max_queued_samples=8))
    reader = threading.Thread(target=lambda: got.extend(call), daemon=True)
    reader.start()
    wait_for(sim.hub.camera_wanted)
    report = run_check(f"127.0.0.1:{sim.port}", seconds=60)   # the LiDAR and IMU clients that start the clock
    assert sim.engine.done.wait(30)
    sim.stop()
    reader.join(10)
    assert not reader.is_alive() and report.camera_ok()

    recorded = {e.camera.header.sequence_number: e.camera
                for e in iter_pbscan(tmp_path / "rec_c.pbscan") if e.WhichOneof("entry") == "camera"}
    assert len(got) > 10
    for m in got:
        assert m == recorded[m.header.sequence_number]
    assert encodes[0] == len(recorded)                  # once per frame for the recorder and the clients together


# ---------------- start-up errors and stubs -------------------------------

def test_an_unusable_listen_address_is_a_one_line_error_and_a_bug_is_not(traj, capsys, monkeypatch):
    # 203.0.113.1 (TEST-NET-3) is no address of this machine. A merely busy port would not do: gRPC binds with
    # SO_REUSEPORT and shares it.
    argv = ["serve", "--scene", str(ROOT / "scenes" / "single_room.yaml"), "--headless", "--trajectory", traj,
            "--port", "0", "--host"]
    assert cli.main([*argv, "203.0.113.1"]) == 1
    assert "cannot listen on 203.0.113.1" in capsys.readouterr().err

    def bug(self):
        raise RuntimeError("a real bug")
    monkeypatch.setattr(Simulation, "run_headless", bug)
    with pytest.raises(RuntimeError, match="a real bug"):
        cli.main([*argv, "127.0.0.1"])


def test_start_keeps_the_error_of_a_camera_that_cannot_open(gl, traj, tmp_path, monkeypatch):
    for error in (StartupError("no context"), KeyError("a bug")):
        def broken(self, error=error):
            raise error
        monkeypatch.setattr(CameraRenderer, "open", broken)
        sim = make(traj, tmp_path, "e", CameraConfig(**SMALL))
        with pytest.raises(type(error)) as e:
            sim.start()
        assert e.value is error


def test_stubs_older_than_their_proto_are_regenerated(tmp_path, monkeypatch):
    here, protos = tmp_path / "stubs", tmp_path / "proto"
    here.mkdir()
    protos.mkdir()
    for p in _proto.PROTOS:
        (protos / f"{p}.proto").write_text("")
        (here / f"{p}_pb2.py").write_text("")
        (here / f"{p}_pb2_grpc.py").write_text("")
    monkeypatch.setattr(_proto, "HERE", here)
    monkeypatch.setattr(_proto, "PROTO_DIR", protos)
    assert _proto.generated()
    later = (here / "recording_pb2.py").stat().st_mtime + 10
    os.utime(protos / "recording.proto", (later, later))
    assert not _proto.generated()
    ran = []
    monkeypatch.setattr(_proto.subprocess, "run", lambda cmd, check: ran.append(cmd))
    _proto.generate()
    assert len(ran) == 1 and str(protos / "recording.proto") in ran[0]
    (protos / "recording.proto").unlink()                  # no protos: the stubs that are there are used
    assert _proto.generated()

