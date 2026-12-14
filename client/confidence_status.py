"""The confidence part of `GetStatus`, for the viewer's Confidence folder (no viser here).

`SlamStatus.confidence` (the latest registered scan) and `confidence_window` (the last completed window of 20 scans)
are absent from a server from before the confidence, until the first registered scan and after a reset; the viewer
then hides everything this module describes. The figures are scan-to-map and not calibrated (readme and
docs/arch.md, "Confidence"): relative to the map, which the server takes as exact, and optimistic.

Everything here is pure: the status becomes a `ConfidenceView`; the LED, the HTML rows, the "pose determined by"
split, the plot history and the covariance ellipsoid's geometry are functions of it.
"""

import html
import math
from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Any

import numpy as np

from connection import led_row_html
from placement import matrix_to_wxyz

TRANSLATION_LOCALIZABILITY_GATE = 0.03
"""Below this smallest translation information per point the LED turns amber: the localization start's default
`init_min_translation_information` (dimensionless, at most 1/3)."""
ROTATION_LOCALIZABILITY_GATE = 0.1
"""Likewise for the rotation information per point, m^2: the default `init_min_rotation_information`."""
LOW_LIDAR_SHARE = 5.0
"""The server's warning threshold (ConfidenceMonitor::kLowLidarShare); the window counts scans below it."""
POSE_DIMENSIONS = 6
ELLIPSOID_SIGMAS = 3.0
"""The ellipsoid is drawn at this many standard deviations."""
HISTORY_SECONDS = 120.0

GREEN = "#2fb344"
AMBER = "#f59f00"
RED = "#e03131"
GREY = "#868e96"
LIDAR_COLOR = "#228be6"
IMU_COLOR = "#be4bdb"


Vector3 = tuple[float, float, float]


def _vector3(values: Any) -> Vector3:
    if len(values) != 3:
        return (0.0, 0.0, 0.0)
    return (float(values[0]), float(values[1]), float(values[2]))


def _directions(values: Any) -> tuple[Vector3, Vector3, Vector3]:
    """Three unit vectors, one after the other (the proto's layout)."""
    if len(values) != 9:
        zero = (0.0, 0.0, 0.0)
        return (zero, zero, zero)
    return (_vector3(values[0:3]), _vector3(values[3:6]), _vector3(values[6:9]))


@dataclass(frozen=True)
class ScanView:
    """`SlamStatus.confidence`: the latest registered scan. When `valid` is False only the identity is set."""

    scan: int = 0
    stamp_ns: int = 0
    valid: bool = False
    degenerate: bool = False
    sigma_position_m: float = 0.0
    sigma_position_axis: Vector3 = (0.0, 0.0, 0.0)
    sigma_rotation_rad: float = 0.0
    sigma_rotation_axis: Vector3 = (0.0, 0.0, 0.0)
    lidar_share: float = 0.0
    imu_share: float = 0.0
    lidar_consistency: float = 0.0
    sigma0_m: float = 0.0
    translation_information: Vector3 = (0.0, 0.0, 0.0)
    """Ascending, per point; `translation_directions[k]` belongs to value k (sensor frame)."""
    translation_directions: tuple[Vector3, Vector3, Vector3] = ((0.0, 0.0, 0.0),) * 3
    rotation_information: Vector3 = (0.0, 0.0, 0.0)
    rotation_directions: tuple[Vector3, Vector3, Vector3] = ((0.0, 0.0, 0.0),) * 3
    sensor_covariance: tuple[float, ...] = ()
    """36 values, row-major, [position, rotation], sensor-centred, sensor frame (empty when not valid)."""

    def sensor_covariance_matrix(self) -> np.ndarray | None:
        if len(self.sensor_covariance) != 36:
            return None
        return np.asarray(self.sensor_covariance, dtype=np.float64).reshape(6, 6)


@dataclass(frozen=True)
class WindowView:
    """`SlamStatus.confidence_window`: the last completed window of 20 registered scans."""

    first_scan: int = 0
    last_scan: int = 0
    scans: int = 0
    valid: int = 0
    degenerate: int = 0
    sigma_position_median_m: float = 0.0
    sigma_position_max_m: float = 0.0
    sigma_rotation_max_rad: float = 0.0
    lidar_share_min: float = 0.0
    lidar_share_median: float = 0.0
    lidar_consistency_median: float = 0.0
    sigma0_median_m: float = 0.0
    translation_localizability_min: float = 0.0
    translation_localizability_min_scan: int = 0
    rotation_localizability_min: float = 0.0
    rotation_localizability_min_scan: int = 0
    low_lidar_share_scans: int = 0


@dataclass(frozen=True)
class ConfidenceView:
    """What the Confidence folder shows; both parts None for a status without a confidence."""

    scan: ScanView | None = None
    window: WindowView | None = None

    @property
    def present(self) -> bool:
        return self.scan is not None


def view_from_status(status: Any) -> ConfidenceView:
    scan = None
    if status.HasField("confidence"):
        c = status.confidence
        scan = ScanView(
            scan=c.scan,
            stamp_ns=c.stamp_ns,
            valid=c.valid,
            degenerate=c.degenerate,
            sigma_position_m=c.sigma_position_m,
            sigma_position_axis=_vector3(c.sigma_position_axis),
            sigma_rotation_rad=c.sigma_rotation_rad,
            sigma_rotation_axis=_vector3(c.sigma_rotation_axis),
            lidar_share=c.lidar_share,
            imu_share=c.imu_share,
            lidar_consistency=c.lidar_consistency,
            sigma0_m=c.sigma0_m,
            translation_information=_vector3(c.translation_information),
            translation_directions=_directions(c.translation_directions),
            rotation_information=_vector3(c.rotation_information),
            rotation_directions=_directions(c.rotation_directions),
            sensor_covariance=tuple(float(v) for v in c.sensor_covariance),
        )
    window = None
    if status.HasField("confidence_window"):
        w = status.confidence_window
        window = WindowView(
            first_scan=w.first_scan,
            last_scan=w.last_scan,
            scans=w.scans,
            valid=w.valid,
            degenerate=w.degenerate,
            sigma_position_median_m=w.sigma_position_median_m,
            sigma_position_max_m=w.sigma_position_max_m,
            sigma_rotation_max_rad=w.sigma_rotation_max_rad,
            lidar_share_min=w.lidar_share_min,
            lidar_share_median=w.lidar_share_median,
            lidar_consistency_median=w.lidar_consistency_median,
            sigma0_median_m=w.sigma0_median_m,
            translation_localizability_min=w.translation_localizability_min,
            translation_localizability_min_scan=w.translation_localizability_min_scan,
            rotation_localizability_min=w.rotation_localizability_min,
            rotation_localizability_min_scan=w.rotation_localizability_min_scan,
            low_lidar_share_scans=w.low_lidar_share_scans,
        )
    return ConfidenceView(scan, window)


class Led(Enum):
    GREEN = GREEN
    AMBER = AMBER
    RED = RED
    GREY = GREY

    @property
    def color(self) -> str:
        return self.value


def led_state(view: ConfidenceView) -> tuple[Led, str]:
    """The LED and why: red when the latest scan is invalid or degenerate, amber when the last window's smallest
    translation or rotation localizability is below the start alignment's gate, green otherwise."""
    if view.scan is None:
        return Led.GREY, "no registered scan yet"
    if not view.scan.valid:
        return Led.RED, f"scan {view.scan.scan}: no constraints"
    if view.scan.degenerate:
        return Led.RED, f"scan {view.scan.scan}: degenerate, the LiDAR leaves a direction free"
    window = view.window
    if window is not None:
        weak = []
        if window.translation_localizability_min < TRANSLATION_LOCALIZABILITY_GATE:
            weak.append(
                f"translation localizability {window.translation_localizability_min:.3f} < "
                f"{TRANSLATION_LOCALIZABILITY_GATE} (scan {window.translation_localizability_min_scan})"
            )
        if window.rotation_localizability_min < ROTATION_LOCALIZABILITY_GATE:
            weak.append(
                f"rotation localizability {window.rotation_localizability_min:.3f} m² < "
                f"{ROTATION_LOCALIZABILITY_GATE} (scan {window.rotation_localizability_min_scan})"
            )
        if weak:
            return Led.AMBER, f"weak in scans {window.first_scan}-{window.last_scan}: " + "; ".join(weak)
        return Led.GREEN, f"well constrained in scans {window.first_scan}-{window.last_scan}"
    return Led.GREEN, "well constrained (no full window yet)"


def pose_split(lidar_share: float) -> tuple[float, float]:
    """The fractions of the pose's 6 dimensions the LiDAR and the IMU determine.

    Exact, not an approximation: the shares tr(H^-1 H_s) split into the pose block and the rest, and the pose block
    of tr(H^-1 H) is 6. The LiDAR's information H_L touches only the pose columns, so all of the LiDAR share lies in
    the pose block, and the IMU groups (preintegration and prior) determine the remaining 6 - lidar_share there. On a
    LiDAR-only scan the share is 6 (or the rank, when degenerate) and the IMU part is 0.
    """
    lidar = min(max(lidar_share / POSE_DIMENSIONS, 0.0), 1.0)
    return lidar, 1.0 - lidar


def _fmt(value: float, scale: float, digits: int) -> str:
    if math.isinf(value):
        return "∞"
    return f"{value * scale:.{digits}f}"


def _axis(axis: Vector3) -> str:
    return f"[{axis[0]:.2f} {axis[1]:.2f} {axis[2]:.2f}]"


def _row(text_html: str, color: str = "inherit") -> str:
    return f'<div style="font-size:0.85em;padding:0.05em 0.75em;color:{color}">{text_html}</div>'


def led_html(view: ConfidenceView) -> str:
    led, reason = led_state(view)
    return led_row_html(led.color, f"Confidence: {html.escape(reason)}")


def numbers_html(view: ConfidenceView) -> str:
    """sigma position with its axis, sigma rotation, sigma0 and c_L of the latest scan."""
    scan = view.scan
    if scan is None or not scan.valid:
        return _row("Latest scan: no confidence (no constraints)")
    return (
        _row(
            f"σ position {_fmt(scan.sigma_position_m, 1e3, 2)} mm along {_axis(scan.sigma_position_axis)} (sensor frame)"
        )
        + _row(f"σ rotation {_fmt(scan.sigma_rotation_rad, 1e3, 3)} mrad about {_axis(scan.sigma_rotation_axis)}")
        + _row(f"σ0 {_fmt(scan.sigma0_m, 1e3, 1)} mm, c<sub>L</sub> {scan.lidar_consistency:.2f}")
        + _row(f"scan {scan.scan}; scan-to-map, not calibrated", GREY)
    )


def bar_html(view: ConfidenceView) -> str:
    """'Pose determined by': the LiDAR's and the IMU's fractions of the pose's 6 dimensions."""
    scan = view.scan
    if scan is None or not scan.valid:
        return ""
    lidar, imu = pose_split(scan.lidar_share)
    return (
        _row("Pose determined by")
        + '<div style="display:flex;margin:0.1em 0.75em;height:0.9em;border-radius:0.2em;overflow:hidden">'
        f'<div style="width:{100 * lidar:.1f}%;background:{LIDAR_COLOR}"></div>'
        f'<div style="width:{100 * imu:.1f}%;background:{IMU_COLOR}"></div></div>'
        + _row(
            f'<span style="color:{LIDAR_COLOR}">LiDAR {100 * lidar:.0f} %</span> · '
            f'<span style="color:{IMU_COLOR}">IMU {100 * imu:.0f} %</span>'
            f" (share {scan.lidar_share:.2f} of 6)"
        )
    )


def localizability_html(view: ConfidenceView) -> str:
    """The smallest translation and rotation information per point of the latest scan, with the weakest direction,
    coloured against the gates."""
    scan = view.scan
    if scan is None or not scan.valid:
        return ""
    t, r = scan.translation_information[0], scan.rotation_information[0]
    t_color = GREEN if t >= TRANSLATION_LOCALIZABILITY_GATE else AMBER
    r_color = GREEN if r >= ROTATION_LOCALIZABILITY_GATE else AMBER
    return _row(
        f'Localizability: translation <span style="color:{t_color}">{t:.3f}</span> along '
        f"{_axis(scan.translation_directions[0])}, rotation "
        f'<span style="color:{r_color}">{r:.3f} m²</span> about {_axis(scan.rotation_directions[0])}'
    )


def window_html(view: ConfidenceView) -> str:
    window = view.window
    if window is None:
        return _row("Last window: none yet (20 scans)", GREY)
    low_color = AMBER if window.low_lidar_share_scans else "inherit"
    return _row(
        f"Scans {window.first_scan}-{window.last_scan}: max σ {_fmt(window.sigma_position_max_m, 1e3, 2)} mm / "
        f"{_fmt(window.sigma_rotation_max_rad, 1e3, 3)} mrad, min LiDAR share {window.lidar_share_min:.2f}, "
        f'<span style="color:{low_color}">{window.low_lidar_share_scans} below {LOW_LIDAR_SHARE:.0f}</span>'
    )


class ConfidenceHistory:
    """Per poll, the last window's max sigma position (mm) and min LiDAR share, over the last `seconds`."""

    def __init__(self, seconds: float = HISTORY_SECONDS) -> None:
        self._seconds = seconds
        self._samples: deque[tuple[float, float, float]] = deque()

    def add(self, now: float, view: ConfidenceView) -> None:
        if view.window is not None:
            sigma = view.window.sigma_position_max_m * 1e3
            self._samples.append((now, sigma if math.isfinite(sigma) else math.nan, view.window.lidar_share_min))
        while self._samples and now - self._samples[0][0] > self._seconds:
            self._samples.popleft()

    def clear(self) -> None:
        self._samples.clear()

    def arrays(self, now: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Seconds relative to `now` (negative), sigma (mm), share."""
        if not self._samples:
            empty = np.zeros(0, dtype=np.float64)
            return empty, empty.copy(), empty.copy()
        data = np.asarray(self._samples, dtype=np.float64)
        return data[:, 0] - now, data[:, 1], data[:, 2]


@dataclass(frozen=True)
class Ellipsoid:
    """A unit sphere scaled by `radii` along its own axes, then rotated by `wxyz` (sensor frame)."""

    radii: np.ndarray
    wxyz: np.ndarray


MIN_RADIUS_M = 1e-5
"""A zero radius would make a flat, invisible mesh."""


def position_ellipsoid(
    sensor_covariance: np.ndarray, exaggeration: float = 1.0, sigmas: float = ELLIPSOID_SIGMAS
) -> Ellipsoid | None:
    """The `sigmas`-sigma ellipsoid of the position block of a 6x6 sensor covariance, its radii multiplied by
    `exaggeration`. None only when the block has a non-finite entry, which the server never sends.

    A degenerate scan does not show here: the server sends the covariance of the observable part (a pseudo-inverse),
    so the block stays finite with about zero variance along the free direction, where the true sigma is infinite.
    Use `ellipsoid_for()`, which refuses such a scan, to decide what to draw."""
    block = np.asarray(sensor_covariance, dtype=np.float64)[:3, :3]
    if not np.all(np.isfinite(block)):
        return None
    block = 0.5 * (block + block.T)
    values, vectors = np.linalg.eigh(block)
    if np.linalg.det(vectors) < 0.0:
        vectors[:, 0] = -vectors[:, 0]  # a rotation, not a reflection
    radii = np.maximum(sigmas * np.sqrt(np.clip(values, 0.0, None)) * exaggeration, MIN_RADIUS_M)
    return Ellipsoid(radii=radii, wxyz=matrix_to_wxyz(vectors))


def ellipsoid_for(view: ConfidenceView, exaggeration: float) -> Ellipsoid | None:
    """What the viewer draws for the latest scan, or None to hide the ellipsoid: none without a valid scan, and none
    for a degenerate scan or an infinite position sigma, whose finite (pseudo-inverse) covariance would draw a flat
    ellipsoid exactly along the direction the LiDAR leaves free. Any degeneracy hides it, a rotation-only one too."""
    scan = view.scan
    if scan is None or not scan.valid or scan.degenerate or not math.isfinite(scan.sigma_position_m):
        return None
    covariance = scan.sensor_covariance_matrix()
    return position_ellipsoid(covariance, exaggeration) if covariance is not None else None
