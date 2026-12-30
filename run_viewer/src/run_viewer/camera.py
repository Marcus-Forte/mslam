"""Reads the calibration of the camera that took a run's images. Nothing here knows of Rerun."""

import json
import re
import sys
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image

# A string, which stays, or a comment. A string can hold a "//".
_STRING_OR_COMMENT = re.compile(r'("(?:\\.|[^"\\])*")|//[^\n]*|/\*.*?\*/', re.DOTALL)


class CameraError(Exception):
    """The calibration cannot be used; the text says why."""


@dataclass(frozen=True)
class Camera:
    """A file as `config/camera_placeholder.jsonc`, whose comments say what the values mean. mslam reads the same file,
    by the same rules (src/config/CameraConfig.cc)."""

    name: str  # of the file
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    translation: list[float]
    rotation: list[float]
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


def _is_number(value: object, limit: float = sys.float_info.max) -> bool:
    """Not for NaN and infinity, which Python's JSON accepts."""
    return isinstance(value, int | float) and not isinstance(value, bool) and abs(value) <= limit


def _is_side(value: object) -> bool:
    return isinstance(value, int) and _is_number(value, 65500) and value >= 1  # 65500: the most a JPEG can have


def _is_focal_length(value: object) -> bool:
    return _is_number(value) and value > 0


def _is_triple(value: object, limit: float = sys.float_info.max) -> bool:
    return isinstance(value, list) and len(value) == 3 and all(_is_number(number, limit) for number in value)


# Every key of the file: all are required, and there are no others.
_RULES = {
    "width": (_is_side, "must be a number of pixels"),
    "height": (_is_side, "must be a number of pixels"),
    "fx": (_is_focal_length, "must be a number > 0"),
    "fy": (_is_focal_length, "must be a number > 0"),
    "cx": (_is_number, "must be a number"),
    "cy": (_is_number, "must be a number"),
    "translation": (lambda value: _is_triple(value, 10), "must be [x, y, z] in metres, each at most 10"),
    "rotation": (_is_triple, "must be [roll, pitch, yaw] in radians"),
    "time_offset_ms": (lambda value: _is_number(value, 1000), "must be a number of at most 1000"),
}


def load_camera(path: Path) -> Camera:
    try:
        values = json.loads(_STRING_OR_COMMENT.sub(lambda match: match[1] or " ", path.read_text(encoding="utf-8")))
    except (OSError, ValueError) as error:
        raise CameraError(f"camera calibration {path}: {error}") from error
    if not isinstance(values, dict):
        raise CameraError(f"camera calibration {path}: the top level must be an object")
    for key in values:
        if key not in _RULES:
            raise CameraError(f"camera calibration {path}: unknown key '{key}'")
    for key, (is_valid, rule) in _RULES.items():
        if key not in values:
            raise CameraError(f"camera calibration {path}: '{key}' is missing")
        if not is_valid(values[key]):
            raise CameraError(f"camera calibration {path}: '{key}' {rule}")
    return Camera(name=path.name, **values)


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
                f"{camera.name} is for images of {camera.width}x{camera.height}, {path} has {size[0]}x{size[1]}"
            )
