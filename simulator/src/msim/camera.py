"""Pinhole camera on the sensor, rendered by MuJoCo offscreen from the pose history.

The camera is rigid on the sensor: a position (m) and an attitude (yaw, pitch up, roll in degrees, the same
convention as the scripted trajectories, `R = Rz(yaw) Ry(-pitch_up) Rx(roll)`) in the sensor frame (x forward, y left,
z up). With the defaults it sits at the sensor origin and looks along sensor +x.

Optical frame (OpenCV): x to the right of the image, y down, z forward along the optical axis. Mounted with a zero
attitude it is the sensor frame turned so that z = sensor x, x = sensor -y, y = sensor -z. A point `P` in that frame
lands on the pixel

    u = fx * X / Z + cx,   v = fy * Y / Z + cy,   fx = fy = (height / 2) / tan(fovy / 2),
    cx = width / 2,        cy = height / 2        (pixel EDGE convention)

where the pixel with index (col, row) covers [col, col + 1) x [row, row + 1) and its centre is (col + .5, row + .5);
in the pixel-centre convention (OpenCV, centres at integers) that is cx = (width - 1) / 2, cy = (height - 1) / 2.
The vertical field of view is `fovy`, the horizontal one follows from the aspect ratio (square pixels). Ideal lens: no
distortion, no rolling shutter, no motion blur, no exposure. A frame is one instant (global shutter): the pose of the
history at the frame's own timestamp.

The sensor's own marker geoms (`sensor_body`, `sensor_nose`, which follow the mocap body) are moved to a geom group
that is not drawn, so they never show up, neither at the camera's place nor at the start pose. Only the renderer's own
copy of the model is changed; the viewer's MJCF is not.

A GL context belongs to one thread: `open`, `render` and `close` must all run on the same thread (the engine's).
"""

from __future__ import annotations

import functools
import io
import math
import re
from dataclasses import dataclass

import numpy as np

from .errors import StartupError
from .geometry import quat_from_rot, rot_from_yaw_pitch
from .history import PoseHistory
from .scene import Scene

CAMERA_NAME = "msim_camera"
MARKER_GEOMS = ("sensor_body", "sensor_nose")
HIDDEN_GEOM_GROUP = 5          # MuJoCo draws groups 0..2 by default
JPEG_QUALITY = 85              # the real CameraService default

# Optical frame (x right, y down, z forward) expressed in the sensor frame (x forward, y left, z up): the columns.
R_SENSOR_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
# MuJoCo cameras look along -z with y up: the optical frame with y and z flipped.
_OPTICAL_TO_MUJOCO = np.diag([1.0, -1.0, -1.0])


@dataclass(frozen=True)
class CameraConfig:
    width: int = 640
    height: int = 480
    fovy_deg: float = 60.0
    rate_hz: float = 10.0
    position: tuple[float, float, float] = (0.0, 0.0, 0.0)   # m, in the sensor frame
    yaw_deg: float = 0.0
    pitch_deg: float = 0.0     # positive = looking up
    roll_deg: float = 0.0      # positive = right-hand rotation about the sensor x axis
    # Not locked to the scans (every 48 ms from 0) nor to the IMU (every 5 ms from 1.3 ms).
    phase_ns: int = 7_300_000

    def __post_init__(self) -> None:
        if not (self.width >= 2 and self.height >= 2):
            raise ValueError(f"camera size must be at least 2x2 pixels, got {self.width}x{self.height}")
        if self.width > 8192 or self.height > 8192:
            raise ValueError(f"camera size is limited to 8192 pixels per side, got {self.width}x{self.height}")
        if not 1.0 <= self.fovy_deg <= 170.0:
            raise ValueError(f"camera fovy must be between 1 and 170 degrees, got {self.fovy_deg}")
        if not 0.0 < self.rate_hz <= 1000.0:   # the pose history has a 1 ms resolution
            raise ValueError(f"camera rate must be in (0, 1000] Hz, got {self.rate_hz}")
        values = (*self.position, self.yaw_deg, self.pitch_deg, self.roll_deg)
        if not all(math.isfinite(v) for v in values):
            raise ValueError(f"camera position and attitude must be finite numbers, got {values}")
        if max(abs(v) for v in self.position) > 5.0:
            raise ValueError(f"camera position {self.position} is more than 5 m from the sensor")

    @property
    def period_ns(self) -> int:
        return int(round(1e9 / self.rate_hz))

    @property
    def focal_px(self) -> float:
        return 0.5 * self.height / math.tan(0.5 * math.radians(self.fovy_deg))

    @property
    def principal_point(self) -> tuple[float, float]:
        """(cx, cy) in the pixel-edge convention: the image centre."""
        return 0.5 * self.width, 0.5 * self.height

    def rotation_sensor_optical(self) -> np.ndarray:
        """Optical frame to sensor frame."""
        r_mount = rot_from_yaw_pitch(math.radians(self.yaw_deg), math.radians(self.pitch_deg),
                                     math.radians(self.roll_deg))
        return r_mount @ R_SENSOR_OPTICAL

    def project(self, p_optical: np.ndarray) -> np.ndarray:
        """Pixel (u, v), pixel-edge convention, of points (N, 3) in the optical frame."""
        p = np.atleast_2d(p_optical)
        cx, cy = self.principal_point
        f = self.focal_px
        return np.stack([f * p[:, 0] / p[:, 2] + cx, f * p[:, 1] / p[:, 2] + cy], axis=1)

    def describe(self) -> str:
        return (f"{self.width}x{self.height}, fovy {self.fovy_deg:g} deg, {self.rate_hz:g} Hz, position "
                f"{self.position} m, yaw/pitch/roll {self.yaw_deg:g}/{self.pitch_deg:g}/{self.roll_deg:g} deg")


@dataclass
class CameraFrame:
    t_ns: int            # the instant it was rendered from (= header.timestamp)
    seq: int
    rgb: np.ndarray      # (height, width, 3) uint8

    @functools.cached_property
    def jpeg(self) -> bytes:
        """Encoded on first use and kept: the clients and the recorder share these bytes."""
        return encode_jpeg(self.rgb)


def encode_jpeg(rgb: np.ndarray, quality: int = JPEG_QUALITY) -> bytes:
    from PIL import Image
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


def _mjcf_with_camera(mjcf: str, cfg: CameraConfig) -> str:
    tag = f'    <camera name="{CAMERA_NAME}" fovy="{cfg.fovy_deg:.9g}"/>\n'
    out, n = re.subn(r"(\n *<worldbody>\n)", lambda m: m.group(1) + tag, mjcf, count=1)
    if n != 1:
        raise ValueError("the scene's MJCF has no <worldbody> line to put the camera in")
    return out


class CameraRenderer:
    """Renders RGB frames from the pose history. Call `open`, `render` and `close` from one thread."""

    def __init__(self, scene: Scene, cfg: CameraConfig) -> None:
        self.cfg = cfg
        self._mjcf = _mjcf_with_camera(scene.to_mjcf(), cfg)
        self._r_sensor_mj = cfg.rotation_sensor_optical() @ _OPTICAL_TO_MUJOCO
        self._p_sensor = np.asarray(cfg.position, dtype=np.float64)
        self._model = None
        self._data = None
        self._renderer = None

    def open(self) -> None:
        try:
            import mujoco   # reads MUJOCO_GL and fails here when it names a backend that does not exist
        except Exception as e:
            raise StartupError(self._gl_message(e)) from e
        model = mujoco.MjModel.from_xml_string(self._mjcf)
        for name in MARKER_GEOMS:
            model.geom_group[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)] = HIDDEN_GEOM_GROUP
        # the MJCF says 1280x720; a larger image needs a larger offscreen buffer
        model.vis.global_.offwidth = max(int(model.vis.global_.offwidth), self.cfg.width)
        model.vis.global_.offheight = max(int(model.vis.global_.offheight), self.cfg.height)
        try:
            renderer = mujoco.Renderer(model, self.cfg.height, self.cfg.width)
        except Exception as e:   # no display, no GL driver, no permission: the message depends on the platform
            raise StartupError(self._gl_message(e)) from e
        self._model, self._data, self._renderer = model, mujoco.MjData(model), renderer

    @staticmethod
    def _gl_message(e: Exception) -> str:
        return (f"cannot create an offscreen OpenGL context for the camera ({type(e).__name__}: {e}). Run on a machine "
                "with a GPU or a display, or set MUJOCO_GL (egl, osmesa) to a backend that works there.")

    def render(self, history: PoseHistory, t_ns: int) -> np.ndarray:
        """The image seen from the sensor's pose at `t_ns` (one instant: no motion blur, global shutter)."""
        import mujoco
        s = history.sample(t_ns)
        r_ws, p_ws = s.R[0], s.p[0]
        model, data = self._model, self._data
        model.cam_pos[0] = p_ws + r_ws @ self._p_sensor
        model.cam_quat[0] = quat_from_rot(r_ws @ self._r_sensor_mj)
        mujoco.mj_kinematics(model, data)
        mujoco.mj_camlight(model, data)   # cam_xpos / cam_xmat
        self._renderer.update_scene(data, camera=CAMERA_NAME)
        return self._renderer.render().copy()

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
