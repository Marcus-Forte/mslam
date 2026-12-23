"""Camera feed row: whether the SLAM server receives the camera from its sensor server (`SlamStatus.camera`).

It comes from `GetStatus`, not from the image stream, so "frames do not reach the SLAM server" and "frames do not
reach the viewer" can be told apart. No viser here.

States:

* green, receiving: frames are arriving at the SLAM server.
* amber, no frames: the SLAM server relays the camera, but nothing arrived in the last 2 s (or ever).
* grey, off: no relay ("camera" off in the server's config, or an on-board sensor).
* no row: the SLAM server is unreachable or from before the relay.
"""

import sys
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Any

from connection import led_row_html

PROTO_GEN_DIR = Path(__file__).resolve().parent / "proto_gen"
if str(PROTO_GEN_DIR) not in sys.path:
    sys.path.insert(0, str(PROTO_GEN_DIR))

from proto_gen import slam_pb2  # noqa: E402


class CameraFeed(Enum):
    ABSENT = ("", "")
    OFF = ("off", "#868e96")
    NO_FRAMES = ("no frames", "#f59f00")
    RECEIVING = ("receiving", "#2fb344")

    @property
    def label(self) -> str:
        return self.value[0]

    @property
    def color(self) -> str:
        return self.value[1]


_FEEDS = {
    slam_pb2.CAMERA_FEED_OFF: CameraFeed.OFF,
    slam_pb2.CAMERA_FEED_NO_FRAMES: CameraFeed.NO_FRAMES,
    slam_pb2.CAMERA_FEED_RECEIVING: CameraFeed.RECEIVING,
}


@dataclass(frozen=True)
class CameraFeedInfo:
    """The camera part of `SlamStatus`; the default is that of a server without one."""

    feed: CameraFeed = CameraFeed.ABSENT
    rate_hz: float = 0.0
    """0 when unknown."""
    width: int = 0
    height: int = 0
    lost: int = 0
    age_ms: int = -1
    """Since the last frame; -1 if none has arrived."""

    @property
    def relayed(self) -> bool:
        """The SLAM server relays a camera, so its image stream is worth opening."""
        return self.feed in (CameraFeed.NO_FRAMES, CameraFeed.RECEIVING)


def camera_info_from_status(status: Any) -> CameraFeedInfo:
    if not status.HasField("camera"):
        return CameraFeedInfo()
    camera = status.camera
    feed = _FEEDS.get(camera.feed, CameraFeed.ABSENT)
    if feed is CameraFeed.ABSENT:
        return CameraFeedInfo()
    return CameraFeedInfo(feed, camera.rate_hz, camera.width, camera.height, camera.frames_lost, camera.frame_age_ms)


def camera_feed_html(info: CameraFeedInfo) -> str:
    """The status row; an empty string when there is nothing to report."""
    if info.feed is CameraFeed.ABSENT:
        return ""
    parts = [info.feed.label]
    if info.feed is CameraFeed.RECEIVING:
        if info.rate_hz > 0:
            parts.append(f"{info.rate_hz:.1f} Hz")
        parts.append(f"{info.width}x{info.height}")
        if info.lost:
            parts.append(f"{info.lost} lost")
    elif info.feed is CameraFeed.NO_FRAMES and info.age_ms >= 0:
        parts.append(f"last one {info.age_ms / 1000:.0f} s ago")
    return led_row_html(info.feed.color, f"Camera at the SLAM server: {', '.join(parts)}")
