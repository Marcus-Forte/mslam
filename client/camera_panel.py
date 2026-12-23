"""viser glue of the camera: a "Camera" folder with the LED, the image and its rate, size and age.

The image comes from the sensor server given with `--camera`, else from the SLAM server, which relays it. In the second
case the folder stays hidden, and no stream is opened, until `GetStatus` reports a camera feed (`show_feed`)."""

import logging
import threading
from typing import Any

import numpy as np

from camera_status import CameraFeedInfo
from camera_stream import CameraStream
from camera_view import DISPLAY_RATE_HZ, CameraView, camera_led_html, info_html

logger = logging.getLogger(__name__)

JPEG_QUALITY = 85
"""viser takes pixels, not JPEG bytes (as of 1.1.1), so each shown frame is encoded once more, at the quality the
sensor server uses by default."""


class CameraPanel:
    def __init__(self, server: Any, address: str, wait_for_feed: bool = False) -> None:
        self._stream = CameraStream(address)
        self._folder = server.gui.add_folder("Camera", visible=not wait_for_feed)
        with self._folder:
            led = server.gui.add_html(camera_led_html(self._stream.snapshot().state, address))
            self._image = server.gui.add_image(
                np.zeros((1, 1, 3), dtype=np.uint8), format="jpeg", jpeg_quality=JPEG_QUALITY, visible=False
            )
            info = server.gui.add_html(info_html("no frame yet"))
        self._view = CameraView(
            self._stream,
            show_image=self._show_image,
            show_led=lambda content: setattr(led, "content", content),
            show_info=lambda content: setattr(info, "content", content),
        )
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="camera-display", daemon=True)
        self._lock = threading.Lock()  # guards the three flags: `show_feed` runs on the status polling thread
        self._started = False
        self._wanted = not wait_for_feed
        self._opened = False

    def start(self) -> None:
        with self._lock:
            self._started = True
            self._open_if_wanted()

    def show_feed(self, info: CameraFeedInfo) -> None:
        """Open the stream once the SLAM server relays a camera. It stays open: the stream reports what happens to it."""
        if not info.relayed:
            return
        with self._lock:
            self._wanted = True
            self._open_if_wanted()

    def _open_if_wanted(self) -> None:
        if not (self._started and self._wanted) or self._opened or self._stop.is_set():
            return
        self._opened = True
        self._folder.visible = True
        self._stream.start()
        self._thread.start()

    def close(self) -> None:
        with self._lock:  # no stream is opened after this
            self._stop.set()
        self._stream.stop()
        if self._thread.is_alive():
            self._thread.join(5.0)

    def _show_image(self, rgb: np.ndarray) -> None:
        # viser keeps only the newest pending update of an element per browser, so a slow one skips frames.
        self._image.image = rgb
        self._image.visible = True

    def _run(self) -> None:
        while not self._stop.wait(1.0 / DISPLAY_RATE_HZ):
            try:
                self._view.tick()
            except Exception:
                logger.exception("Camera display failed")
