"""What the camera panel shows, from a `CameraStream`: the image, the LED row and one line of text. No viser.

`tick()` is called at most `DISPLAY_RATE_HZ` times a second. It decodes only the newest frame, so a camera faster than
that (or a slow decode) drops frames instead of building up a delay. An image that stopped being live is redrawn
greyed with "STALE" across it.
"""

import html
import time
from collections.abc import Callable

import cv2
import numpy as np

from camera_stream import STALE_AFTER_SEC, CameraSnapshot, CameraState, CameraStream
from connection import led_row_html

DISPLAY_RATE_HZ = 15.0


def decode_mjpeg(data: bytes) -> np.ndarray | None:
    """An (height, width, 3) RGB image, or None if `data` cannot be decoded."""
    bgr = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
    return None if bgr is None else cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def mark_stale(rgb: np.ndarray) -> np.ndarray:
    """A dimmed grey copy of `rgb` with "STALE" across the middle."""
    grey = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY) // 2
    out = cv2.cvtColor(grey, cv2.COLOR_GRAY2RGB)
    height, width = grey.shape
    scale = width / 200.0
    thickness = max(1, round(2 * scale))
    (text_width, text_height), _ = cv2.getTextSize("STALE", cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
    origin = ((width - text_width) // 2, (height + text_height) // 2)
    cv2.putText(out, "STALE", origin, cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 170, 0), thickness, cv2.LINE_AA)
    return out


def camera_led_html(state: CameraState, address: str) -> str:
    return led_row_html(state.color, f"Camera <code>{html.escape(address)}</code>: {state.label}")


def info_html(text: str) -> str:
    return f'<div style="padding:0.1em 0.75em;font-size:0.8em">{html.escape(text)}</div>'


def info_text(snapshot: CameraSnapshot, size: tuple[int, int] | None, age: float | None, live: bool) -> str:
    """`size` (width, height) and `age` (s) are those of the image on screen, None if there is none."""
    if size is None or age is None:
        parts = [snapshot.detail or "no frame yet"]
    elif live:
        rate = "rate unknown" if snapshot.rate_hz is None else f"{snapshot.rate_hz:.1f} Hz received (wall clock)"
        parts = [f"{size[0]}x{size[1]}", rate, f"age {age:.1f} s"]
    else:
        parts = ["STALE", f"{size[0]}x{size[1]}", f"last frame {age:.0f} s ago"]
        if snapshot.detail:
            parts.append(snapshot.detail)
    if snapshot.rejected:
        parts.append(f"{snapshot.rejected} bad frame{'s' if snapshot.rejected != 1 else ''} skipped")
    return ", ".join(parts)


class CameraView:
    """Calls `show_image(rgb)`, `show_led(html)` and `show_info(html)` when what they show changes."""

    def __init__(
        self,
        stream: CameraStream,
        show_image: Callable[[np.ndarray], None],
        show_led: Callable[[str], None],
        show_info: Callable[[str], None],
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._stream = stream
        self._show_image = show_image
        self._show_led = show_led
        self._show_info = show_info
        self._clock = clock
        self._seen = 0
        self._image: np.ndarray | None = None  # the image on screen, before any stale marking
        self._arrived = 0.0  # when its frame arrived
        self._marked_stale = False
        self._led = ""
        self._info = ""

    def tick(self) -> None:
        snapshot = self._stream.snapshot()
        if snapshot.frame is not None and snapshot.serial != self._seen:
            self._seen = snapshot.serial
            image = decode_mjpeg(snapshot.frame.image_data)
            if image is None:
                self._stream.reject("the JPEG cannot be decoded")
                snapshot = self._stream.snapshot()
            else:
                assert snapshot.arrived is not None
                self._image, self._arrived, self._marked_stale = image, snapshot.arrived, False
                self._show_image(image)

        # Freshness is that of the image on screen: frames that arrive but cannot be decoded do not keep it live.
        age = None if self._image is None else max(0.0, self._clock() - self._arrived)
        live = snapshot.state is CameraState.STREAMING and age is not None and age <= STALE_AFTER_SEC
        if self._image is not None and not live and not self._marked_stale:
            self._marked_stale = True
            self._show_image(mark_stale(self._image))

        state = snapshot.state
        if state is CameraState.STREAMING and not live:
            state = CameraState.IDLE
        size = None if self._image is None else (self._image.shape[1], self._image.shape[0])
        led = camera_led_html(state, self._stream.address)
        info = info_html(info_text(snapshot, size, age, live))
        if led != self._led:
            self._led = led
            self._show_led(led)
        if info != self._info:
            self._info = info
            self._show_info(info)
