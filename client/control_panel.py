"""The viewer's own GUI controls (viser glue): the status rows, the view settings, the run buttons and the camera
reset. viser lays elements out in creation order; `viewer.py` creates these between the other panels."""

import logging
from collections.abc import Callable
from typing import Any

import grpc

from camera_status import CameraFeedInfo, camera_feed_html
from connection import ConnectionState, led_html
from follow import FOLLOW_MODES, FollowMode
from proto_gen import slam_pb2
from sensor_status import GraphInfo, SensorState, graph_led_html, sensor_led_html
from trust_status import TrustView, trust_html

logger = logging.getLogger(__name__)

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
            initial_value=FollowMode.OFF.value,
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


def _send(name: str, rpc: Callable[[Any], Any], on_success: Callable[[], None] | None = None) -> None:
    try:
        rpc(slam_pb2.Empty())
        if on_success is not None:
            on_success()
        logger.info("Sent %s command", name)
    except grpc.RpcError as exc:
        logger.error("%s RPC failed: %s", name, exc)


def add_reset_camera_button(gui: Any, on_click: Callable[[], None]) -> None:
    """The "Reset camera (R)" button and the page's `r` shortcut for it."""
    button = gui.add_button(RESET_CAMERA_LABEL, hint="Look at the origin from the default viewpoint (shortcut: R).")
    gui.add_html(RESET_CAMERA_KEY_HTML)

    @button.on_click
    def _on_reset_camera(_: Any) -> None:
        on_click()
