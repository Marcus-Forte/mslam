"""Sensor LED: whether the SLAM server is connected to its sensor server.

The SLAM server answers the unary `GetStatus` RPC with the state of its own link to the sensor server; the monitor
polls it about once a second. This is a different link from the one `connection.py` shows (viewer to SLAM server).

States:

* green, streaming: connected, and both LiDAR and IMU samples are arriving.
* amber, connected, no data: connected, but samples are not arriving on both streams (a paused playback server, an
  idle sensor).
* red, disconnected: the sensor server is unreachable.
* grey, on-board sensor: the SLAM server reads a local sensor (`remote_scanner` is "local"); there is no link.
* grey, unknown: the SLAM server cannot say, or the viewer cannot ask: it is unreachable (see the connection LED) or
  too old to implement `GetStatus`. The viewer keeps working with an old server, just without this LED.
"""

import html
import logging
import queue
import threading
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
from typing import Any

import grpc

from camera_status import CameraFeedInfo, camera_info_from_status
from led import AMBER, BLUE, GREEN, GREY, RED, led_row_html
from localization_status import LocalizationView, view_from_status
from proto_gen import slam_pb2
from run_status import RunView
from run_status import view_from_status as run_view_from_status
from trust_status import TrustView
from trust_status import view_from_status as trust_view_from_status

logger = logging.getLogger(__name__)

POLL_INTERVAL_SEC = 1.0
RPC_TIMEOUT_SEC = 2.0
"""A status call that takes longer than this counts as the SLAM server being unreachable."""


class SensorState(Enum):
    STREAMING = ("streaming", GREEN)
    IDLE = ("connected, no data", AMBER)
    DISCONNECTED = ("disconnected", RED)
    NOT_APPLICABLE = ("on-board sensor", GREY)
    UNKNOWN = ("unknown", GREY)
    SERVER_UNREACHABLE = ("unknown (SLAM server unreachable)", GREY)
    SERVER_TOO_OLD = ("unknown (SLAM server too old)", GREY)

    @property
    def label(self) -> str:
        return self.value[0]

    @property
    def color(self) -> str:
        return self.value[1]


_LINK_TO_STATE = {
    slam_pb2.SENSOR_LINK_STREAMING: SensorState.STREAMING,
    slam_pb2.SENSOR_LINK_CONNECTED_IDLE: SensorState.IDLE,
    slam_pb2.SENSOR_LINK_DISCONNECTED: SensorState.DISCONNECTED,
    slam_pb2.SENSOR_LINK_NOT_APPLICABLE: SensorState.NOT_APPLICABLE,
}


def state_from_status(status: Any) -> SensorState:
    """The LED state for a `SlamStatus` message; a link value this viewer does not know is UNKNOWN."""
    return _LINK_TO_STATE.get(status.sensor_link, SensorState.UNKNOWN)


@dataclass(frozen=True)
class GraphInfo:
    """The pose-graph part of `SlamStatus`. `pose_graph` is False for the odometry strategy (and for a server too
    old to say), in which case the counts are 0."""

    pose_graph: bool = False
    keyframes: int = 0
    loop_closures: int = 0


def graph_info_from_status(status: Any) -> GraphInfo:
    if status.strategy != slam_pb2.SLAM_STRATEGY_POSE_GRAPH:
        return GraphInfo()
    return GraphInfo(True, status.keyframes, status.loop_closures)


def graph_led_html(info: GraphInfo) -> str:
    """The status row for the pose graph; an empty string for odometry (nothing to show)."""
    if not info.pose_graph:
        return ""
    closures = f"{info.loop_closures} loop closure{'s' if info.loop_closures != 1 else ''}"
    return led_row_html(BLUE, f"Pose graph: {info.keyframes} keyframes, {closures}")


def sensor_led_html(state: SensorState, address: str) -> str:
    prefix = f"Sensor <code>{html.escape(address)}</code>" if address else "Sensor"
    return led_row_html(state.color, f"{prefix}: {state.label}")


class _Watched[T]:
    """One part of the status: the latest value polled, and the one last reported to `on_change`."""

    def __init__(self, initial: T, on_change: Callable[[T], None] | None) -> None:
        self.latest = initial
        self.reported = initial
        self._on_change = on_change

    @property
    def changed(self) -> bool:
        return self.latest != self.reported

    def announce(self) -> None:
        """Report the value held, changed or not (once, at start)."""
        if self._on_change is not None:
            self._on_change(self.reported)

    def publish(self, force: bool = False) -> None:
        """Report the latest value if it differs from the last one reported, or if forced."""
        if force or self.changed:
            self.reported = self.latest
            self.announce()


class SensorStatusMonitor:
    """Polls `GetStatus` and calls `on_change(state, address)` whenever either changes (from its own thread), and once
    at start."""

    def __init__(
        self,
        stub: Any,
        on_change: Callable[[SensorState, str], None],
        poll_interval: float = POLL_INTERVAL_SEC,
        rpc_timeout: float = RPC_TIMEOUT_SEC,
        on_graph: Callable[[GraphInfo], None] | None = None,
        on_localization: Callable[[LocalizationView], None] | None = None,
        on_camera: Callable[[CameraFeedInfo], None] | None = None,
        on_trust: Callable[[TrustView], None] | None = None,
        on_run: Callable[[RunView], None] | None = None,
    ) -> None:
        """`on_graph(info)` (optional) is called from the polling thread when the pose-graph part of the status
        changes, and once at start with the default (odometry) info. `on_localization(view)` (optional) likewise
        for the localization part: the default (absent) view at start, and again whenever it changes, also back to
        the default when the SLAM server cannot be reached. `on_camera(info)` (optional) likewise for the camera feed
        (`camera_status.py`): the default (absent) info at start, on changes, and again when the SLAM server cannot be
        reached. `on_trust(view)` (optional) likewise for the trust part (`trust_status.py`), which changes with every
        registered scan, so about once per poll while the server runs. `on_run(view)` (optional) likewise for the run
        part (`run_status.py`), and once more after `report_run()`."""
        self._stub = stub
        self._poll_interval = poll_interval
        self._rpc_timeout = rpc_timeout
        self._sensor = _Watched((SensorState.UNKNOWN, ""), lambda link: on_change(*link))
        self._graph = _Watched(GraphInfo(), on_graph)
        self._localization = _Watched(LocalizationView(), on_localization)
        self._camera = _Watched(CameraFeedInfo(), on_camera)
        self._trust = _Watched(TrustView(), on_trust)
        self._run = _Watched(RunView(), on_run)
        self._run_reports: queue.SimpleQueue[Callable[[], None]] = queue.SimpleQueue()
        self._parts = (self._sensor, self._graph, self._localization, self._camera, self._trust, self._run)
        self._thread: threading.Thread | None = None

    def poll_once(self) -> tuple[SensorState, str]:
        """Ask for the status once; returns the sensor link and keeps the other parts for the next report."""
        try:
            status = self._stub.GetStatus(slam_pb2.Empty(), timeout=self._rpc_timeout)
        except grpc.RpcError as exc:
            # The pose-graph row keeps its last counts; the other parts no longer hold.
            self._localization.latest = LocalizationView()
            self._camera.latest = CameraFeedInfo()
            self._trust.latest = TrustView()
            self._run.latest = RunView()
            if exc.code() == grpc.StatusCode.UNIMPLEMENTED:
                return SensorState.SERVER_TOO_OLD, ""
            return SensorState.SERVER_UNREACHABLE, ""
        self._graph.latest = graph_info_from_status(status)
        self._localization.latest = view_from_status(status)
        self._camera.latest = camera_info_from_status(status)
        self._trust.latest = trust_view_from_status(status)
        self._run.latest = run_view_from_status(status)
        return state_from_status(status), status.sensor_address

    def report_run(self, then: Callable[[], None]) -> None:
        """Report the run part after the next poll even if it is unchanged, then call `then` (from the polling thread;
        this from any thread). For a viewer whose request was just accepted and that waits for a status from after it:
        the run part may read the same as before (a run that cannot be saved can end as the last one did)."""
        self._run_reports.put(then)

    def start(self, should_stop: Callable[[], bool], wait: Callable[[float], bool]) -> None:
        """Start polling; `wait(seconds)` sleeps and returns True when the viewer shuts down."""
        for part in self._parts:
            part.announce()
        self._thread = threading.Thread(target=self._loop, args=(should_stop, wait), daemon=True)
        self._thread.start()

    def _loop(self, should_stop: Callable[[], bool], wait: Callable[[float], bool]) -> None:
        while not should_stop():
            # Taken before the call: an answer already under way may be from before the request.
            then = None if self._run_reports.empty() else self._run_reports.get()
            self._sensor.latest = self.poll_once()
            if self._sensor.changed:
                self._log(*self._sensor.latest)
            for part in self._parts:
                part.publish(force=then is not None and part is self._run)
            if then is not None:
                then()
            if wait(self._poll_interval):
                return

    @staticmethod
    def _log(state: SensorState, address: str) -> None:
        where = f" {address}" if address else ""
        if state is SensorState.DISCONNECTED:
            logger.warning("Sensor server%s: %s", where, state.label)
        elif state in (SensorState.SERVER_UNREACHABLE, SensorState.UNKNOWN):
            # The connection LED and its log line already cover an unreachable SLAM server.
            logger.debug("Sensor status: %s", state.label)
        elif state is SensorState.SERVER_TOO_OLD:
            logger.warning("The SLAM server does not implement GetStatus: the sensor LED stays unknown.")
        else:
            logger.info("Sensor server%s: %s", where, state.label)
