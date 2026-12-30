"""The calibration of the camera that took a run's images. Nothing here knows of Rerun."""

import json
import re
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image

_STRING = r'("(?:\\.|[^"\\])*")'
_STRING_OR_COMMENT = re.compile(_STRING + r"|//[^\n]*|/\*.*?\*/", re.DOTALL)
_STRING_OR_LAST_COMMA = re.compile(_STRING + r"|,(?=\s*[}\]])")


class CameraError(Exception):
    """The calibration of the run cannot be used; the text says why."""


@dataclass(frozen=True)
class Camera:
    """The block `camera_calibration` of mslam's configuration (`CameraCalibration`, include/mslam/config/
    CameraConfig.hh, says what the values mean)."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    translation: np.ndarray
    rotation: np.ndarray
    time_offset_ms: float

    def time_offset_ns(self) -> int:
        return round(self.time_offset_ms * 1e6)

    def mounting_rotation(self) -> np.ndarray:
        """Rx * Ry * Rz: from a camera with the LiDAR's axes (x along the view, y left, z up) to the LiDAR frame."""
        (sx, sy, sz), (cx, cy, cz) = np.sin(self.rotation), np.cos(self.rotation)
        about_x = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
        about_y = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
        about_z = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
        return about_x @ about_y @ about_z


def read_camera(config: Path) -> Camera | None:
    """The calibration in the config.jsonc of a run; None if it has none. mslam checked the values when it started."""
    try:
        block = _parse_jsonc(config.read_text(encoding="utf-8-sig")).get("camera_calibration")
        if block is None:
            return None
        return Camera(
            width=int(block["width"]),
            height=int(block["height"]),
            **{key: float(block[key]) for key in ("fx", "fy", "cx", "cy", "time_offset_ms")},
            **{key: np.array(block[key], dtype=np.float64).reshape(3) for key in ("translation", "rotation")},
        )
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
        raise CameraError(f"{config}: {type(error).__name__}: {error}") from error


def check_image_sizes(camera: Camera, images: Iterable[Path]) -> None:
    """Refuses images of another size than the calibration is for: they would be drawn in the wrong place."""
    for path in images:
        try:
            with Image.open(path) as image:  # reads the header only
                size = image.size
        except OSError:
            continue  # not an image: Rerun says so where it would be
        if size != (camera.width, camera.height):
            raise CameraError(
                f"the calibration is for images of {camera.width}x{camera.height}, {path.name} has {size[0]}x{size[1]}"
            )


def _parse_jsonc(text: str) -> dict:
    """JSON with what mslam's reader takes besides: comments, and a comma after the last element."""
    for pattern in (_STRING_OR_COMMENT, _STRING_OR_LAST_COMMA):
        text = pattern.sub(lambda match: match[1] or " ", text)
    return json.loads(text)
