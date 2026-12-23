"""Simulation engine: one clock, one trajectory, the sensor streams.

Time is a nanosecond integer clock starting at `start_ns` (tick 0). The kinematic
body is stepped every 1 ms into the pose history; IMU samples (every 5 ms) and
LiDAR scans (every 48 ms, 9600 points 5 us apart) and, if there is a camera, its frames
(`CameraConfig.period_ns`, from a fixed phase) are produced from that history in timestamp
order as soon as the clock has passed them. A scan is published when
its last point has been "acquired", with `header.timestamp` = its FIRST point,
like the real driver. A camera frame is one instant (global shutter): it is made when the
clock reaches its timestamp, from the pose at that timestamp, and only if someone wants it
(a frame gets a sequence number only if it was produced for a consumer).

The camera's GL context belongs to the engine thread: it is opened, used and closed there.
`ready` is set once that is settled; `error` then holds why the engine could not start.

Pacing: `speed > 0` sleeps so that simulated time follows wall time x speed;
`speed == 0` runs as fast as the sinks accept data (deterministic; use the
lossless `block` back-pressure of the hub so nothing is dropped).
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass
from typing import Callable

import numpy as np

from .geometry import quat_from_rot
from .camera import CameraFrame, CameraRenderer
from .history import TICK_NS, PoseHistory
from .motion import Kin, MotionSource
from .sensors import ImuModel, ImuSample, LidarModel, ScanData

log = logging.getLogger("msim.engine")


@dataclass
class GroundTruth:
    t_ns: int
    seq: int
    p: np.ndarray   # (3,)
    q: np.ndarray   # (4,) w,x,y,z
    R: np.ndarray   # (3,3)


@dataclass
class EngineConfig:
    start_ns: int = 1_000_000_000_000
    imu_period_ns: int = 5_000_000
    scan_period_ns: int = 48_000_000
    imu_phase_ns: int = 1_300_000   # IMU is not phase-locked to the scans
    scan_phase_ns: int = 0
    speed: float = 1.0              # 0 = unpaced
    history_capacity: int = 8192


def kin_to_history_row(k: Kin):
    return k.p, quat_from_rot(k.R), k.v, k.a, k.w


class SimEngine:
    def __init__(self, motion: MotionSource, lidar: LidarModel | None, imu: ImuModel,
                 config: EngineConfig | None = None, camera: CameraRenderer | None = None) -> None:
        self.cfg = config or EngineConfig()
        self.motion, self.lidar, self.imu, self.camera = motion, lidar, imu, camera
        self.history = PoseHistory(self.cfg.start_ns, self.cfg.history_capacity)
        self.imu_sinks: list[Callable[[ImuSample], None]] = []
        self.scan_sinks: list[Callable[[ScanData, GroundTruth], None]] = []
        self.camera_sinks: list[Callable[[CameraFrame], None]] = []
        self.scan_wanted: Callable[[], bool] = lambda: bool(self.scan_sinks)
        self.camera_wanted: Callable[[], bool] = lambda: bool(self.camera_sinks)
        self.start_gate: Callable[[threading.Event], None] | None = None
        self.on_finish: list[Callable[[], None]] = []
        self.stop_event = threading.Event()
        self.done = threading.Event()
        self.ready = threading.Event()   # the camera (if any) is open, or could not be: see `error`
        self.error: Exception | None = None
        self.latest: Kin | None = None   # for the viewer (atomic reference swap)
        self.latest_t_ns = self.cfg.start_ns
        self._imu_seq = 0
        self._scan_seq = 0
        self._cam_seq = 0

    # -- helpers -----------------------------------------------------------
    def _append(self, k: Kin) -> None:
        self.history.append(*kin_to_history_row(k))
        self.latest = k
        self.latest_t_ns = self.history.latest_ns

    def run(self) -> None:
        try:
            if self.camera is not None:
                try:
                    self.camera.open()
                except Exception as e:
                    self.error = e   # `Simulation.start` raises it on the caller's thread
                    return
            self.ready.set()
            self._run()
        finally:
            if self.camera is not None:
                self.camera.close()
            self.ready.set()
            self.done.set()
            for cb in self.on_finish:
                cb()

    def _run(self) -> None:
        cfg = self.cfg
        if self.start_gate is not None:
            self.start_gate(self.stop_event)
        if self.stop_event.is_set():
            return
        self._append(self.motion.initial())
        scan_idx = 0
        cam = self.camera.cfg if self.camera else None
        cam_idx = 0
        n_pts = self.lidar.points_per_scan if self.lidar else 0
        span_ns = int(np.rint((n_pts - 1) * 1e9 / self.lidar.points_per_second)) if self.lidar else 0
        wall0 = time.perf_counter()
        k = 0
        warned = False
        while not self.stop_event.is_set():
            # produce everything that is due at the current history end, oldest first
            now_ns = self.history.latest_ns
            while True:
                t_imu = cfg.start_ns + cfg.imu_phase_ns + self._imu_seq * cfg.imu_period_ns
                t_scan0 = cfg.start_ns + cfg.scan_phase_ns + scan_idx * cfg.scan_period_ns
                t_scan_end = t_scan0 + span_ns
                t_cam = cfg.start_ns + cam.phase_ns + cam_idx * cam.period_ns if cam else 0
                due_imu = t_imu <= now_ns
                due_scan = self.lidar is not None and t_scan_end <= now_ns
                due_cam = cam is not None and t_cam <= now_ns
                if not (due_imu or due_scan or due_cam):
                    break
                if due_cam and (not due_imu or t_cam < t_imu) and (not due_scan or t_cam < t_scan_end):
                    self._emit_camera(t_cam)
                    cam_idx += 1
                elif due_imu and (not due_scan or t_imu <= t_scan_end):
                    self._emit_imu(t_imu)
                else:
                    self._emit_scan(t_scan0, scan_idx)
                    scan_idx += 1
                if self.stop_event.is_set():
                    return
            if self.motion.finished:
                return
            # advance one tick
            k += 1
            if cfg.speed > 0.0:
                delay = wall0 + k * TICK_NS * 1e-9 / cfg.speed - time.perf_counter()
                if delay > 0.0:
                    self.stop_event.wait(delay)
                elif delay < -0.5 and not warned:
                    warned = True
                    log.warning("simulation is %.2f s behind real time (ray casting too slow?)", -delay)
            self._append(self.motion.step(k * TICK_NS * 1e-9, TICK_NS * 1e-9))

    def _emit_imu(self, t_ns: int) -> None:
        """Every IMU sample is made and numbered, consumer or not."""
        sample = self.imu.sample(self.history, t_ns, self._imu_seq)
        self._imu_seq += 1
        for sink in self.imu_sinks:
            sink(sample)

    def _emit_scan(self, t0_ns: int, index: int) -> None:
        """Cast scan `index` of the timeline if wanted; only then does it get a sequence number."""
        if not self.scan_wanted():
            return
        scan = self.lidar.scan(self.history, t0_ns, index)
        scan.seq = self._scan_seq
        self._scan_seq += 1
        g = self.history.sample(scan.t_end_ns)
        gt = GroundTruth(scan.t_end_ns, scan.seq, g.p[0], g.q[0], g.R[0])
        for sink in self.scan_sinks:
            sink(scan, gt)

    def _emit_camera(self, t_ns: int) -> None:
        """Render the frame of `t_ns` if wanted; only then does it get a sequence number."""
        if not self.camera_wanted():
            return
        frame = CameraFrame(t_ns, self._cam_seq, self.camera.render(self.history, t_ns))
        self._cam_seq += 1
        for sink in self.camera_sinks:
            sink(frame)

    def start_thread(self) -> threading.Thread:
        t = threading.Thread(target=self.run, name="msim-engine", daemon=True)
        t.start()
        return t

    def stop(self) -> None:
        self.stop_event.set()
