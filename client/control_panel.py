"""The viewer's own GUI controls (viser glue): the status rows, the view settings, the run and save buttons and
the camera resets. viser lays elements out in creation order; `viewer.py` creates these between the other panels."""

import logging
import threading
from collections.abc import Callable
from typing import Any

import grpc

from camera_status import CameraFeedInfo, camera_feed_html
from connection import ConnectionState, led_html
from follow import FOLLOW_MODES, FollowMode
from proto_gen import slam_pb2
from save_status import SaveState, SaveView, failure_reason, save_html
from sensor_status import GraphInfo, SensorState, graph_led_html, sensor_led_html
from trust_status import TrustView, trust_html

logger = logging.getLogger(__name__)

SAVE_RPC_TIMEOUT_SEC = 5.0
"""`SaveRun` returns at once; only an unreachable server or a hanging folder takes this long."""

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


class RunButtons:
    """Start, Stop and Reset. `on_reset` runs after the server has accepted a reset."""

    def __init__(self, gui: Any, stub: Any, on_reset: Callable[[], None]) -> None:
        start = gui.add_button("Start")
        stop = gui.add_button("Stop")
        reset = gui.add_button("Reset")

        @start.on_click
        def _on_start(_: Any) -> None:
            _send("Start", stub.Start)

        @stop.on_click
        def _on_stop(_: Any) -> None:
            _send("Stop", stub.Stop)

        @reset.on_click
        def _on_reset(_: Any) -> None:
            _send("Reset", stub.Reset, on_reset)


class SaveButton:
    """ "Save run" and the line under it, hidden until the status has a save part. `on_accepted` runs after the server
    has taken a request and the line says so; it must make the next poll call `show_status`, changed or not, or a save
    that ends like the one before it would leave the button disabled."""

    def __init__(self, gui: Any, stub: Any, on_accepted: Callable[[], None]) -> None:
        self._stub = stub
        self._on_accepted = on_accepted
        # The status thread and the click handlers both write the two handles.
        self._lock = threading.Lock()
        self._button = gui.add_button(
            "Save run", visible=False, hint="Save the run so far into a new folder on the SLAM server."
        )
        self._line = gui.add_html("", visible=False)

        @self._button.on_click
        def _on_save(_: Any) -> None:
            self._save()

    def show_status(self, view: SaveView) -> None:
        with self._lock:
            self._button.disabled = view.state is SaveState.SAVING
            self._line.content = save_html(view)
            self._button.visible = view.present
            self._line.visible = view.present

    def _save(self) -> None:
        try:
            reply = self._stub.SaveRun(slam_pb2.Empty(), timeout=SAVE_RPC_TIMEOUT_SEC)
        except grpc.RpcError as exc:
            reason = failure_reason(exc)
            logger.error("SaveRun RPC failed: %s", reason)
            # The line only: whether a save is under way is for the status to say.
            with self._lock:
                self._line.content = save_html(SaveView(True, SaveState.FAILED, error=reason))
            return
        logger.info("Saving the run as %s", reply.folder)
        with self._lock:
            self._button.disabled = True
            self._line.content = save_html(SaveView(True, SaveState.SAVING, reply.folder))
        # Last: a poll made for this must not be overwritten by the lines above.
        self._on_accepted()


def _send(name: str, rpc: Callable[[Any], Any], on_success: Callable[[], None] | None = None) -> None:
    try:
        rpc(slam_pb2.Empty())
        if on_success is not None:
            on_success()
        logger.info("Sent %s command", name)
    except grpc.RpcError as exc:
        logger.error("%s RPC failed: %s", name, exc)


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
