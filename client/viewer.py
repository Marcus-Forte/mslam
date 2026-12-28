"""The viewer: builds the scene, the GUI, the status monitors and the stream consumers, wires them and runs their
threads."""

import logging
import threading
import time

import grpc
import numpy as np

from camera_panel import CameraPanel
from camera_status import CameraFeedInfo
from connection import ConnectionMonitor
from control_panel import RunButtons, SaveButton, StatusRows, ViewControls, add_reset_camera_buttons
from geometry import IDENTITY
from localization_panel import LocalizationPanel
from pose_view import PoseView, pose_to_transform
from proto_gen import slam_pb2_grpc
from scene import SCAN_POINT_SIZE_SCALE, SLAM_NODE, ViewerScene
from sensor_status import SensorStatusMonitor
from stream_consumers import StreamConsumers

logger = logging.getLogger(__name__)

DEFAULT_MAIN_LOOP_INTERVAL_SEC = 0.1


class SlamViewerClient:
    def __init__(self, server_addr: str, viser_port: int, point_size: float, camera_addr: str | None = None) -> None:
        try:
            import viser
        except ModuleNotFoundError as exc:
            raise RuntimeError(
                "viser is not installed in this environment. Install client dependencies first."
            ) from exc

        self._shutdown_event = threading.Event()
        viser_server = viser.ViserServer(host="0.0.0.0", port=viser_port)
        self._scene = ViewerScene(viser_server, point_size)
        self._grpc_channel = grpc.insecure_channel(server_addr)
        control_stub = slam_pb2_grpc.SlamServiceStub(self._grpc_channel)

        # The GUI, in the order it appears.
        gui = viser_server.gui
        rows = StatusRows(gui, server_addr)
        view_controls = ViewControls(gui, self._scene.keyframe_renderer.set_axes_visible)
        self._pose_view = PoseView(
            viser_server, self._scene.world_frame, self._scene.pose_frame, view_controls.follow_mode
        )
        RunButtons(gui, control_stub, on_reset=self._clear_scan_visuals)
        # Below them; hidden until the server says it can save. The monitor is made further down.
        save_button = SaveButton(gui, control_stub, on_accepted=lambda: self._sensor_monitor.report_save())
        # The camera image: from the sensor server with --camera, else relayed by the SLAM server (hidden until it
        # says it has one). Created here because the panel keeps creation order: the image stays in view above the
        # folders that appear later (Set pose).
        self._camera_panel = CameraPanel(viser_server, camera_addr or server_addr, wait_for_feed=camera_addr is None)
        # Mode switch and set-pose tool, next to the buttons above; hidden until the server reports localization.
        self._localization_panel = LocalizationPanel(
            viser_server,
            control_stub,
            node_prefix=SLAM_NODE,
            get_prior=self._pose_view.latest,
            get_root=self._pose_view.world_root,
            point_size=point_size * SCAN_POINT_SIZE_SCALE,
        )
        add_reset_camera_buttons(gui, self._pose_view.reset_camera, self._pose_view.reset_camera_to_sensor)

        def show_camera_feed(info: CameraFeedInfo) -> None:
            rows.show_camera_feed(info)
            self._camera_panel.show_feed(info)

        self._connection_monitor = ConnectionMonitor(server_addr, rows.show_connection)
        self._sensor_monitor = SensorStatusMonitor(
            control_stub,
            rows.show_sensor,
            on_graph=rows.show_graph,
            on_localization=self._localization_panel.show_status,
            on_camera=show_camera_feed,
            on_trust=rows.show_trust,
            on_save=save_button.show_status,
        )
        self._streams = StreamConsumers(
            server_addr,
            self._shutdown_event,
            self._scene,
            on_scan=self._show_scan,
            on_pose=lambda pose: self._pose_view.set_latest(pose_to_transform(pose)),
            on_map_mode=lambda mode: view_controls.show_axes_checkbox(mode == "keyframes"),
        )

    def run(self) -> None:
        stop = (self._shutdown_event.is_set, self._shutdown_event.wait)
        self._connection_monitor.start(*stop)
        self._sensor_monitor.start(*stop)
        for target, args in (
            (self._scene.map_renderer.run, stop),
            (self._scene.keyframe_renderer.run, stop),
            (self._pose_view.run, (self._shutdown_event,)),
        ):
            threading.Thread(target=target, args=args, daemon=True).start()
        self._streams.start()
        self._camera_panel.start()

        try:
            while not self._shutdown_event.is_set():
                time.sleep(DEFAULT_MAIN_LOOP_INTERVAL_SEC)
        except KeyboardInterrupt:
            logger.info("Shutting down...")
            self._shutdown_event.set()
        self._camera_panel.close()
        self._connection_monitor.close()

    def _show_scan(self, points: np.ndarray) -> None:
        self._scene.show_scan(points)
        self._localization_panel.on_scan(points)
        logger.debug("Rendered transformed scan with %d points", len(points))

    def _clear_scan_visuals(self) -> None:
        # The map clears when the stream announces the new epoch (in every viewer, not only this one).
        empty = np.empty((0, 3), dtype=np.float32)
        self._scene.show_scan(empty)
        self._localization_panel.on_scan(empty)
        self._pose_view.set_latest(IDENTITY)
