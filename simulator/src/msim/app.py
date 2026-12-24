"""Wiring: scene + motion + sensors + engine + gRPC server + optional writers."""

from __future__ import annotations

import logging
import signal
import threading
from dataclasses import dataclass, field

import numpy as np

from .camera import CameraConfig, CameraRenderer
from .engine import EngineConfig, SimEngine
from .motion import GameController, Limits, MotionSource, load_trajectory
from .pattern import MID360_POINTS_PER_SCAN, MID360_POINTS_PER_SECOND, load_pattern
from .raycast import BoxCaster, MujocoCaster
from .recorder import GroundTruthWriter, PbscanWriter
from .reflectivity import ReflectivityModel
from .scene import Scene, load_scene
from .sensors import ImuModel, LidarModel
from .streams import SensorHub, SensorServer

log = logging.getLogger("msim")


@dataclass
class SimOptions:
    scene: str
    port: int = 50051
    host: str = "0.0.0.0"
    trajectory: str | None = None
    headless: bool = False
    speed: float = 1.0                 # 1 = real time, 0 = unpaced
    seed: int = 0
    gt_log: str | None = None
    record: str | None = None
    caster: str = "box"                # box | mujoco
    pattern: str = "measured"         # measured | rosette | path to a pattern file
    range_noise: float = 0.0
    intensity_noise: float = 0.0       # relative std of the reported reflectivity
    imu_accel_noise: float = 0.0
    imu_gyro_noise: float = 0.0
    imu_accel_bias_walk: float = 0.0
    imu_gyro_bias_walk: float = 0.0
    imu_accel_bias: tuple[float, float, float] = (0.0, 0.0, 0.0)
    imu_gyro_bias: tuple[float, float, float] = (0.0, 0.0, 0.0)
    wait_for_clients: bool | None = None   # default: on when headless
    exit_when_done: bool = False
    backpressure: str = "auto"         # auto = block when unpaced, drop when paced
    start_ns: int = 1_000_000_000_000
    people: bool = True                # False = leave the scene's walkers out
    show_points: bool = True
    show_ui: bool = False              # viewer: show MuJoCo's left/right panels
    limits: Limits = field(default_factory=Limits)
    camera: CameraConfig | None = None   # None = no camera (the CameraService answers UNAVAILABLE)


class Simulation:
    def __init__(self, opts: SimOptions) -> None:
        self.opts = opts
        self.scene: Scene = load_scene(opts.scene)
        if not opts.people:
            self.scene.people.clear()
        self.controller: GameController | None = None   # only when flown by keyboard
        self.motion = self._make_motion()
        lidar = self._make_lidar()
        imu = self._make_imu()
        camera = CameraRenderer(self.scene, opts.camera) if opts.camera else None
        self.engine = SimEngine(self.motion, lidar, imu, EngineConfig(start_ns=opts.start_ns, speed=opts.speed), camera)

        block = (opts.speed == 0.0) if opts.backpressure == "auto" else opts.backpressure == "block"
        self.hub = SensorHub(block, with_camera=opts.camera is not None)
        self.server = SensorServer(self.hub, f"{opts.host}:{opts.port}")
        self.port = self.server.port

        self._writers: list[GroundTruthWriter | PbscanWriter] = []
        self.points = None
        self._connect_sinks()

        wait = opts.headless if opts.wait_for_clients is None else opts.wait_for_clients
        if wait:
            self.engine.start_gate = lambda ev: self.hub.wait_for_clients(ev)
        self.engine.on_finish.append(self._finished)
        self.thread: threading.Thread | None = None

    def _make_motion(self) -> MotionSource:
        if self.opts.trajectory:
            return load_trajectory(self.opts.trajectory)
        if self.opts.headless:
            raise ValueError("--headless needs --trajectory (there is nobody to fly the sensor)")
        self.controller = GameController(self.scene.start_position, self.scene.start_yaw, self.opts.limits, self.scene)
        return self.controller

    def _make_lidar(self) -> LidarModel:
        opts = self.opts
        caster = BoxCaster(self.scene) if opts.caster == "box" else MujocoCaster(self.scene)
        return LidarModel(caster, load_pattern(opts.pattern, MID360_POINTS_PER_SECOND), MID360_POINTS_PER_SCAN,
                          MID360_POINTS_PER_SECOND, range_noise_std=opts.range_noise,
                          reflectivity=ReflectivityModel.from_scene(self.scene, opts.intensity_noise),
                          rng=np.random.default_rng(opts.seed))

    def _make_imu(self) -> ImuModel:
        opts = self.opts
        # its own stream, so that the IMU noise does not depend on how many points were cast
        return ImuModel(accel_noise_density=opts.imu_accel_noise, gyro_noise_density=opts.imu_gyro_noise,
                        accel_bias_walk=opts.imu_accel_bias_walk, gyro_bias_walk=opts.imu_gyro_bias_walk,
                        accel_bias=opts.imu_accel_bias, gyro_bias=opts.imu_gyro_bias,
                        rng=np.random.default_rng(opts.seed + 1))

    def _connect_sinks(self) -> None:
        """Wire the engine to the streams, the writers and the viewer's points, and say which frames are needed."""
        opts, engine = self.opts, self.engine
        engine.imu_sinks.append(self.hub.on_imu)
        engine.scan_sinks.append(self.hub.on_scan)
        engine.camera_sinks.append(self.hub.on_camera)
        always_scans = False
        if opts.gt_log:
            gt = GroundTruthWriter(opts.gt_log)
            engine.scan_sinks.append(gt)
            self._writers.append(gt)
            always_scans = True
        if opts.record:
            rec = PbscanWriter(opts.record)
            engine.imu_sinks.append(rec.on_imu)
            engine.scan_sinks.append(rec.on_scan)
            engine.camera_sinks.append(rec.on_camera)
            self._writers.append(rec)
            always_scans = True
        if not opts.headless and opts.show_points:
            from .viewer import ScanPoints
            self.points = ScanPoints()
            engine.scan_sinks.append(self.points)
            always_scans = True
        engine.scan_wanted = lambda: always_scans or self.hub.lidar_wanted()
        # a recording gets every frame, whether or not a client is connected
        engine.camera_wanted = lambda: opts.record is not None or self.hub.camera_wanted()

    def _close_writers(self) -> None:
        for w in self._writers:
            w.close()
        self._writers.clear()

    def _finished(self) -> None:
        self._close_writers()
        if self.opts.exit_when_done and not self.engine.stop_event.is_set():
            log.info("Simulation finished; closing the streams.")
            self.hub.close()

    def start(self) -> None:
        self.server.start()
        self.thread = self.engine.start_thread()
        self.engine.ready.wait()   # the camera's GL context is made on the engine thread; fail here, not later
        if self.engine.error is not None:
            self.thread.join(timeout=5.0)
            self.server.stop(0.0)
            self._close_writers()
            raise self.engine.error   # a StartupError, or a bug that keeps its traceback

    def stop(self) -> None:
        self.engine.stop()
        if self.thread:
            self.thread.join(timeout=5.0)
        self.server.stop(1.0)
        self._close_writers()

    def run_headless(self) -> None:
        """Serve until the engine finishes (with exit_when_done) or Ctrl-C."""
        stop = threading.Event()
        signal.signal(signal.SIGINT, lambda *_: stop.set())
        signal.signal(signal.SIGTERM, lambda *_: stop.set())
        self.start()
        print(f"msim serving on port {self.port} ({'real time' if self.opts.speed else 'unpaced'}); Ctrl-C to quit")
        while not stop.is_set():
            if self.engine.done.is_set():
                if self.opts.exit_when_done:
                    stop.wait(1.0)  # let the clients drain their queues
                    break
                print("Trajectory finished; still serving (Ctrl-C to quit).")
                stop.wait()
                break
            stop.wait(0.2)
        self.stop()

    def run_viewer(self) -> None:
        from .viewer import KeyboardControl, run_viewer
        self.start()
        print(f"msim serving on port {self.port}")
        kb = KeyboardControl(self.controller) if self.controller else None
        try:
            run_viewer(self.scene, self.engine, kb, self.points, self.opts.show_ui)
        finally:
            self.stop()
