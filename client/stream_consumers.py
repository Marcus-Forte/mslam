"""The viewer's consumers of the SLAM server's streams: the map (or the keyframes), the transformed scan and the pose.

Each runs in its own thread on its own channel and reconnects until the viewer shuts down.
"""

import logging
import threading
from collections.abc import Callable
from typing import Any

import grpc
import numpy as np

from keyframe_stream import stream_keyframes, uses_pose_graph
from map_stream import stream_map
from points import to_viser_points
from proto_gen import slam_pb2, slam_pb2_grpc
from resumable_stream import ServerTooOldError, StreamEnd
from scene import ViewerScene

logger = logging.getLogger(__name__)

RECONNECT_DELAY_SEC = 5.0
RESYNC_DELAY_SEC = 1.0
KEYFRAME_STREAM_MAX_MESSAGE_BYTES = 64 * 1024 * 1024
"""StreamKeyframes sends one whole keyframe per message; the server allows 64 MiB, gRPC Python's default receive limit
is 4 MiB (about 250k points)."""


class StreamConsumers:
    """The map stream fills the stores of `scene`; `on_scan` gets the transformed scan (map frame, N x 3), `on_pose`
    the pose messages, and `on_map_mode` "map" or "keyframes" once that is decided. All are called from the stream
    threads."""

    def __init__(
        self,
        server_addr: str,
        shutdown: threading.Event,
        scene: ViewerScene,
        on_scan: Callable[[np.ndarray], None],
        on_pose: Callable[[slam_pb2.Pose3D], None],
        on_map_mode: Callable[[str], None],
    ) -> None:
        self._server_addr = server_addr
        self._shutdown = shutdown
        self._scene = scene
        self._on_scan = on_scan
        self._on_pose = on_pose
        self._on_map_mode = on_map_mode
        self._map_mode: str | None = None
        self._server_too_old_logged = False

    def start(self) -> None:
        for stream_name, stream_once in (
            ("map", self._stream_map),
            ("transformed scan", self._stream_scan),
            ("pose", self._stream_pose),
        ):
            threading.Thread(target=self.run_stream, args=(stream_name, stream_once), daemon=True).start()

    def run_stream(self, stream_name: str, stream_once: Callable[[], None]) -> None:
        """Call `stream_once` until the viewer shuts down, waiting `RECONNECT_DELAY_SEC` after a failure."""
        while not self._shutdown.is_set():
            try:
                stream_once()
            except Exception as exc:
                self._log_failure(stream_name, exc)
                if self._shutdown.is_set():
                    return
                logger.info("Reconnecting %s stream in %.1f seconds...", stream_name, RECONNECT_DELAY_SEC)
                if self._shutdown.wait(timeout=RECONNECT_DELAY_SEC):
                    return

    def _log_failure(self, stream_name: str, exc: Exception) -> None:
        if isinstance(exc, ServerTooOldError):
            # One clear error; the retry loop keeps trying at the normal interval, quietly.
            if not self._server_too_old_logged:
                self._server_too_old_logged = True
                logger.error(
                    "The SLAM server at %s does not implement StreamMap: it is too old for this viewer."
                    " Update the server; retrying every %.1f seconds.",
                    self._server_addr,
                    RECONNECT_DELAY_SEC,
                )
            return

        if isinstance(exc, grpc.RpcError):
            logger.error("SLAM %s stream error: %s - %s", stream_name, exc.code().name, exc.details())
            return

        logger.exception("SLAM %s stream crashed", stream_name)

    def choose_map_mode(self, stub: Any) -> str:
        """ "keyframes" when the server runs the pose-graph strategy, else "map". Decided once: the other path's
        store and scene nodes would otherwise be left behind, so a server restarted with another strategy needs the
        viewer restarted (logged)."""
        wanted = "keyframes" if uses_pose_graph(stub) else "map"
        if self._map_mode is None:
            self._map_mode = wanted
            self._on_map_mode(wanted)
            logger.info("Map stream: %s", "StreamKeyframes (pose graph)" if wanted == "keyframes" else "StreamMap")
        elif wanted != self._map_mode:
            logger.error(
                "The SLAM server now runs another strategy (%s); restart the viewer. Keeping %s.",
                wanted,
                self._map_mode,
            )
        return self._map_mode

    def _stream_map(self) -> None:
        options = [("grpc.max_receive_message_length", KEYFRAME_STREAM_MAX_MESSAGE_BYTES)]
        with grpc.insecure_channel(self._server_addr, options=options) as channel:
            stub = slam_pb2_grpc.SlamServiceStub(channel)
            if self.choose_map_mode(stub) == "keyframes":
                # The open keyframe (the scans since the last one) is not in this stream: the live transformed
                # scan, drawn by the scan stream in the map frame, covers it.
                renderer = self._scene.keyframe_renderer
                end = stream_keyframes(
                    stub,
                    self._scene.keyframe_store,
                    on_change=lambda change: renderer.notify() if change.changed else None,
                    should_stop=self._shutdown.is_set,
                )
            else:
                # The local map stays on screen while disconnected; the request resumes from the stored position and
                # the map only clears if the server announces another epoch.
                renderer = self._scene.map_renderer
                end = stream_map(
                    stub,
                    self._scene.map_store,
                    on_change=lambda change: renderer.notify() if change.changed else None,
                    should_stop=self._shutdown.is_set,
                )
        if end is StreamEnd.RESYNC:
            self._shutdown.wait(timeout=RESYNC_DELAY_SEC)

    def _stream_scan(self) -> None:
        self._stream_latest(
            "transformed scan",
            lambda stub: stub.GetTransformedScan(slam_pb2.Empty()),
            lambda cloud: self._on_scan(to_viser_points(cloud)),
        )

    def _stream_pose(self) -> None:
        self._stream_latest("pose", lambda stub: stub.GetPose(slam_pb2.Empty()), self._on_pose)

    def _stream_latest(
        self, stream_name: str, open_stream: Callable[[Any], Any], handle: Callable[[Any], None]
    ) -> None:
        """Hand every message of a stream of latest values to `handle`."""
        logger.info("Connecting to SLAM %s stream at %s", stream_name, self._server_addr)
        with grpc.insecure_channel(self._server_addr) as channel:
            for message in open_stream(slam_pb2_grpc.SlamServiceStub(channel)):
                if self._shutdown.is_set():
                    break
                handle(message)
