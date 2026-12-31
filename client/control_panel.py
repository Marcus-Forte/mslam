"""The viewer's own GUI controls (viser glue): the status rows, the view settings, the run controls and the
camera resets. viser lays elements out in creation order; `viewer.py` creates these between the other panels."""

import logging
import threading
from collections.abc import Callable
from typing import Any

import grpc

from camera_status import CameraFeedInfo, camera_feed_html
from connection import ConnectionState, led_html
from follow import FOLLOW_MODES, FollowMode
from led import outcome_html
from proto_gen import slam_pb2
from run_status import RunView, failure_reason, run_html
from sensor_status import GraphInfo, SensorState, graph_led_html, sensor_led_html
from trust_status import TrustView, trust_html

logger = logging.getLogger(__name__)

RUN_RPC_TIMEOUT_SEC = 5.0
"""`Start` and `Stop` return at once; only an unreachable server or a hanging folder takes this long."""

RAW_DATA_LABEL = "Raw sensor data (.pbscan)"
RAW_DATA_HINT = (
    "Also store the LiDAR, IMU and camera data in the run's folder, as recording.pbscan. dense_cloud then needs only "
    "that folder. It takes up to about 14 GB per hour."
)

PREFIX_LABEL = "Folder prefix"
PREFIX_HINT = 'The run\'s folder is named <prefix>_<local time>. Blanks become "-"; an empty field is "scan".'

RESET_CAMERA_LABEL = "Reset camera (R)"
RESET_CAMERA_KEY_HTML = (
    f'<img src="data:," style="display:none" onerror="'
    "if(!window.__slamResetKey){window.__slamResetKey=1;"
    "window.addEventListener('keydown',function(e){"
    "if(e.key!=='r'&&e.key!=='R')return;if(e.ctrlKey||e.metaKey||e.altKey||e.repeat)return;"
    "var t=document.activeElement;if(t&&/^(INPUT|TEXTAREA|SELECT)$/.test(t.tagName))return;"
    "var b=Array.from(document.querySelectorAll('button')).find(function(x){"
    f"return x.textContent.trim()==='{RESET_CAMERA_LABEL}'}});"
    'if(b){e.preventDefault();b.click();}});}">'
)
"""viser has no keyboard API: this hidden element installs one page-level `r` listener that clicks the reset button."""


class StatusRows:
    """The rows at the top of the panel."""

    def __init__(self, gui: Any, server_addr: str) -> None:
        self._server_addr = server_addr
        # The viewer's link to the SLAM server.
        self._connection = gui.add_html(led_html(ConnectionState.CONNECTING, server_addr))
        # The SLAM server's own link to its sensor server.
        self._sensor = gui.add_html(sensor_led_html(SensorState.UNKNOWN, ""))
        # Whether the SLAM server receives the camera; empty until it says so.
        self._camera = gui.add_html("")
        self._graph = gui.add_html("")
        # How far the pose can be trusted; empty while there is nothing to say.
        self._trust = gui.add_html("")

    def show_connection(self, state: ConnectionState) -> None:
        self._connection.content = led_html(state, self._server_addr)

    def show_sensor(self, state: SensorState, address: str) -> None:
        self._sensor.content = sensor_led_html(state, address)

    def show_camera_feed(self, info: CameraFeedInfo) -> None:
        self._camera.content = camera_feed_html(info)

    def show_graph(self, info: GraphInfo) -> None:
        self._graph.content = graph_led_html(info)

    def show_trust(self, view: TrustView) -> None:
        self._trust.content = trust_html(view)


class ViewControls:
    """The Follow dropdown and the Keyframe axes checkbox."""

    def __init__(self, gui: Any, on_axes_toggled: Callable[[bool], None]) -> None:
        self._follow = gui.add_dropdown(
            "Follow",
            FOLLOW_MODES,
            initial_value=FollowMode.POSITION.value,
            hint="Keep the sensor still on screen and move the world around it, as rviz does with a target frame. "
            "Position: rviz Orbit; Position + yaw: rviz ThirdPersonFollower; Full pose: also roll and pitch.",
        )
        # Pose-graph path only: hidden until the viewer streams keyframes.
        self._axes = gui.add_checkbox(
            "Keyframe axes",
            initial_value=True,
            visible=False,
            hint="Draw a small coordinate axis at each pose-graph keyframe.",
        )

        @self._axes.on_update
        def _on_axes_toggled(_: Any) -> None:
            on_axes_toggled(self._axes.value)

    def follow_mode(self) -> FollowMode:
        return FollowMode(self._follow.value)

    def show_axes_checkbox(self, visible: bool) -> None:
        self._axes.visible = visible


class RunControls:
    """Start, Stop, the folder's prefix, the raw-data checkbox and the run's line. They follow `show_status`: nothing
    can be clicked until the status has a run part.

    `on_sent(done)` runs after the server has taken a request. It must make the next status that is asked for be shown,
    changed or not, and call `done` after that: the buttons stay off until then, so a double click cannot start and
    stop a run."""

    def __init__(self, gui: Any, stub: Any, on_sent: Callable[[Callable[[], None]], None]) -> None:
        self._stub = stub
        self._on_sent = on_sent
        # The status thread and the click handlers both write the handles.
        self._lock = threading.Lock()
        self._view = RunView()
        self._pending = False
        self._failure = ""
        self._start = gui.add_button("Start", disabled=True)
        self._stop = gui.add_button("Stop", disabled=True)
        # Keeps what was typed for the next run.
        self._prefix = gui.add_text(PREFIX_LABEL, initial_value="scan", disabled=True, hint=PREFIX_HINT)
        self._raw_data = gui.add_checkbox(RAW_DATA_LABEL, initial_value=False, disabled=True, hint=RAW_DATA_HINT)
        self._line = gui.add_html("")

        @self._start.on_click
        def _on_start(_: Any) -> None:
            request = slam_pb2.StartRequest(raw_data=self._raw_data.value, prefix="-".join(self._prefix.value.split()))
            self._send("Start", self._start, stub.Start, request)

        @self._stop.on_click
        def _on_stop(_: Any) -> None:
            self._send("Stop", self._stop, stub.Stop, slam_pb2.Empty())

    def show_status(self, view: RunView) -> None:
        with self._lock:
            if view != self._view:
                self._failure = ""
            self._view = view
            self._update()

    def _send(self, name: str, button: Any, rpc: Callable[..., Any], request: Any) -> None:
        with self._lock:
            # A click that was queued before the button went off.
            if button.disabled:
                return
            self._pending = True
            self._failure = ""
            self._update()
        try:
            rpc(request, timeout=RUN_RPC_TIMEOUT_SEC)
        except grpc.RpcError as exc:
            reason = failure_reason(exc)
            logger.error("%s RPC failed: %s", name, reason)
            with self._lock:
                self._pending = False
                self._failure = f"{name} failed: {reason}"
                self._update()
            return
        logger.info("Sent %s command", name)
        self._on_sent(self._done)

    def _done(self) -> None:
        with self._lock:
            self._pending = False
            self._update()

    def _update(self) -> None:
        """Write the handles; the lock is held."""
        view = self._view
        running = view.state == slam_pb2.RUN_STATE_RUNNING
        saving = view.state == slam_pb2.RUN_STATE_SAVING
        idle = view.present and not (running or saving)
        self._start.disabled = self._pending or not idle
        self._stop.disabled = self._pending or not running
        # Without a run the box holds the user's choice.
        if running or saving:
            self._raw_data.value = view.raw_data
        self._raw_data.disabled = self._prefix.disabled = self._pending or not idle
        self._line.content = outcome_html(self._failure, False) if self._failure else run_html(view)


def add_reset_camera_buttons(gui: Any, to_origin: Callable[[], None], to_sensor: Callable[[], None]) -> None:
    """The "Reset camera (R)" button with the page's `r` shortcut for it, and "Reset camera to sensor" below."""
    origin = gui.add_button(RESET_CAMERA_LABEL, hint="Look at the origin from the default viewpoint (shortcut: R).")
    sensor = gui.add_button("Reset camera to sensor", hint="Look at the sensor from the default viewpoint.")
    gui.add_html(RESET_CAMERA_KEY_HTML)

    @origin.on_click
    def _on_reset_camera(_: Any) -> None:
        to_origin()

    @sensor.on_click
    def _on_reset_camera_to_sensor(_: Any) -> None:
        to_sensor()
