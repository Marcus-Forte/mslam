"""The gRPC side of the camera: `CameraService.getCameraFrame` of the **sensor server**, read in its own thread.

This is not the SLAM server (which has no camera code): the viewer connects to the sensor server directly. No viser and
no decoding here; the reader only keeps the newest frame, so nothing downstream can make it fall behind.

States:

* green, streaming: frames are arriving.
* amber, connecting / connected, no frames: no answer yet, or the call is open and silent (a paused playback server).
* grey, server without a camera: UNAVAILABLE "Camera not available", or UNIMPLEMENTED from an older server.
* red, unreachable: no connection, or it was lost.
* red, error: any other gRPC status (for example RESOURCE_EXHAUSTED, too many clients).

Every outcome but a stop is retried after `RECONNECT_DELAY_SEC`.
"""

import logging
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from enum import Enum
from pathlib import Path

import grpc

from connection import MONITOR_CHANNEL_OPTIONS

PROTO_GEN_DIR = Path(__file__).resolve().parent / "proto_gen"
if str(PROTO_GEN_DIR) not in sys.path:
    sys.path.insert(0, str(PROTO_GEN_DIR))

from proto_gen import camera_pb2, camera_pb2_grpc  # noqa: E402

logger = logging.getLogger(__name__)

RECONNECT_DELAY_SEC = 5.0
CONNECT_TIMEOUT_SEC = 2.0
IDLE_GRACE_SEC = 0.5
"""A call that has not failed after this long is reported as connected. A server without a camera refuses at once, so
the LED does not flicker between "connected" and "no camera" on every retry."""
STALE_AFTER_SEC = 2.0
"""Frames older than this are not live (the same age limit as the SLAM server's sensor link)."""
MAX_MESSAGE_BYTES = 64 * 1024 * 1024
"""One JPEG per message; gRPC Python's default receive limit of 4 MiB is too small for a large, detailed image."""
RATE_WINDOW_SEC = 3.0
RATE_WINDOW_FRAMES = 30

CHANNEL_OPTIONS = (*MONITOR_CHANNEL_OPTIONS, ("grpc.max_receive_message_length", MAX_MESSAGE_BYTES))


class CameraState(Enum):
    CONNECTING = ("connecting", "#f59f00")
    STREAMING = ("streaming", "#2fb344")
    IDLE = ("connected, no frames", "#f59f00")
    NO_CAMERA = ("server without a camera", "#868e96")
    UNREACHABLE = ("unreachable", "#e03131")
    ERROR = ("error", "#e03131")

    @property
    def label(self) -> str:
        return self.value[0]

    @property
    def color(self) -> str:
        return self.value[1]


@dataclass(frozen=True)
class CameraSnapshot:
    state: CameraState
    detail: str
    """The server's words for NO_CAMERA and ERROR, else empty."""
    frame: camera_pb2.CameraStreamReply | None
    """The newest acceptable frame, kept across reconnects."""
    serial: int
    """Counts accepted frames, so a reader can tell a new one (sequence numbers restart with the server)."""
    arrived: float | None
    """When `frame` arrived, on this host's monotonic clock. The header stamp is on the sensor's clock (simulated time
    or a device clock), so it says nothing about the age here."""
    rate_hz: float | None
    """Frames received per second of this host's clock; None until two frames of one run have arrived."""
    rejected: int


class CameraStream:
    def __init__(
        self,
        address: str,
        reconnect_delay: float = RECONNECT_DELAY_SEC,
        connect_timeout: float = CONNECT_TIMEOUT_SEC,
    ) -> None:
        self._address = address
        self._reconnect_delay = reconnect_delay
        self._connect_timeout = connect_timeout
        self._stop = threading.Event()
        self._lock = threading.Lock()  # guards everything below
        self._call: grpc.Call | None = None
        self._state = CameraState.CONNECTING
        self._detail = ""
        self._frame: camera_pb2.CameraStreamReply | None = None
        self._serial = 0
        self._arrivals: deque[float] = deque(maxlen=RATE_WINDOW_FRAMES)
        self._arrived: float | None = None
        self._rejected = 0
        self._thread: threading.Thread | None = None

    @property
    def address(self) -> str:
        return self._address

    def snapshot(self) -> CameraSnapshot:
        with self._lock:
            times = self._arrivals
            rate = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else None
            return CameraSnapshot(
                self._state, self._detail, self._frame, self._serial, self._arrived, rate, self._rejected
            )

    def reject(self, reason: str) -> None:
        """Count a frame that cannot be shown. Only the first is logged: a bad source sends them at frame rate."""
        with self._lock:
            self._rejected += 1
            first = self._rejected == 1
        if first:
            logger.warning("Camera %s: skipping a frame (%s); further ones are only counted.", self._address, reason)

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="camera-stream", daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 5.0) -> None:
        """Cancel a blocked read and join the thread."""
        with self._lock:
            self._stop.set()
            if self._call is not None:
                self._call.cancel()
        if self._thread is not None:
            self._thread.join(timeout)

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self._read_once()
            except grpc.RpcError as exc:
                if not self._stop.is_set():
                    self._failed(exc)
            except Exception as exc:
                logger.exception("Camera stream crashed")
                self._set_state(CameraState.ERROR, str(exc))
            if self._stop.wait(self._reconnect_delay):
                return

    def _read_once(self) -> None:
        with grpc.insecure_channel(self._address, options=CHANNEL_OPTIONS) as channel:
            if not self._wait_ready(channel):
                if not self._stop.is_set():
                    self._set_state(CameraState.UNREACHABLE)
                return
            stub = camera_pb2_grpc.CameraServiceStub(channel)
            with self._lock:
                if self._stop.is_set():
                    return
                self._arrivals.clear()  # the gap of a reconnect is not part of the rate
                call = self._call = stub.getCameraFrame(camera_pb2.CameraStreamRequest(max_queued_samples=1))
            # On a timer: the read below must start at once, or frames queue up behind the wait.
            idle = threading.Timer(IDLE_GRACE_SEC, self._report_idle, args=(call,))
            idle.start()
            try:
                for reply in call:
                    self._accept(reply)
            finally:
                idle.cancel()
                idle.join()
                with self._lock:
                    self._call = None
        if not self._stop.is_set():
            self._set_state(CameraState.CONNECTING)  # the server ended the stream

    def _report_idle(self, call: grpc.Call) -> None:
        if call.is_active():
            self._set_state(CameraState.IDLE, only_from_other_than=CameraState.STREAMING)

    def _wait_ready(self, channel: grpc.Channel) -> bool:
        ready = grpc.channel_ready_future(channel)
        deadline = time.monotonic() + self._connect_timeout
        while not self._stop.is_set() and time.monotonic() < deadline:
            try:
                ready.result(timeout=0.05)
                return True
            except grpc.FutureTimeoutError:
                pass
        ready.cancel()
        return False

    def _accept(self, reply: camera_pb2.CameraStreamReply) -> None:
        if reply.encoding != camera_pb2.MJPEG:
            self.reject(f"encoding {reply.encoding}, only MJPEG is shown")
            return
        data = reply.image_data
        # A truncated JPEG still decodes (to a partly grey image), so look for both markers; some cameras pad with 0.
        if not (data.startswith(b"\xff\xd8") and data.rstrip(b"\x00").endswith(b"\xff\xd9")):
            self.reject("not a complete JPEG")
            return
        now = time.monotonic()
        with self._lock:
            while self._arrivals and now - self._arrivals[0] > RATE_WINDOW_SEC:
                self._arrivals.popleft()
            self._arrivals.append(now)
            self._arrived = now
            self._frame = reply
            self._serial += 1
        self._set_state(CameraState.STREAMING)

    def _failed(self, exc: grpc.RpcError) -> None:
        code, details = exc.code(), exc.details() or ""
        if code == grpc.StatusCode.UNIMPLEMENTED:
            self._set_state(CameraState.NO_CAMERA, "the server has no CameraService")
        elif code == grpc.StatusCode.UNAVAILABLE and "Camera not available" in details:
            self._set_state(CameraState.NO_CAMERA, details)
        elif code == grpc.StatusCode.UNAVAILABLE:
            self._set_state(CameraState.UNREACHABLE)
        else:
            self._set_state(CameraState.ERROR, f"{code.name}: {details}")

    def _set_state(self, state: CameraState, detail: str = "", only_from_other_than: CameraState | None = None) -> None:
        with self._lock:
            if only_from_other_than is not None and self._state is only_from_other_than:
                return
            if (state, detail) == (self._state, self._detail):
                return
            self._state, self._detail = state, detail
        quiet = state in (CameraState.STREAMING, CameraState.IDLE, CameraState.CONNECTING)
        log = logger.info if quiet else logger.warning
        log("Camera %s: %s%s", self._address, state.label, f" ({detail})" if detail else "")
