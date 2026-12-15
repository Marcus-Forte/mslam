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
GROUP_COLORS = {"lidar": LIDAR_COLOR, "imu": "#be4bdb", "imu_prior": "#e64980"}
"""Fixed colours for the groups this viewer knows; any other name takes the next colour of FALLBACK_COLORS."""
FALLBACK_COLORS = ("#12b886", "#fab005", "#fd7e14", "#15aabf", "#82c91e", "#7950f2")
UNDETERMINED_COLOR = "#dee2e6"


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
class GroupView:
    """One residual group of the scan's registration (`ScanConfidence.groups`): a sensor, or a part of a sensor's
    model. The names this viewer knows are "lidar", "imu" and "imu_prior"; any other is shown as it is."""

    name: str = ""
    residuals: int = 0
    share: float = 0.0
    pose_share: float = 0.0
    """The part of the 6 pose dimensions this group determines (the pose shares of all groups sum to 6)."""
    redundancy: float = 0.0
    consistency: float = 0.0
    translation_information: Vector3 = (0.0, 0.0, 0.0)
    """The group's own information, absolute, ascending; directions in the sensor frame."""
    translation_directions: tuple[Vector3, Vector3, Vector3] = ((0.0, 0.0, 0.0),) * 3
    rotation_information: Vector3 = (0.0, 0.0, 0.0)
    rotation_directions: tuple[Vector3, Vector3, Vector3] = ((0.0, 0.0, 0.0),) * 3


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
    sigma0_m: float = 0.0
    groups: tuple[GroupView, ...] = ()
    translation_information: Vector3 = (0.0, 0.0, 0.0)
    """Ascending, per point; `translation_directions[k]` belongs to value k (sensor frame)."""
    translation_directions: tuple[Vector3, Vector3, Vector3] = ((0.0, 0.0, 0.0),) * 3
    rotation_information: Vector3 = (0.0, 0.0, 0.0)
    rotation_directions: tuple[Vector3, Vector3, Vector3] = ((0.0, 0.0, 0.0),) * 3
    sensor_covariance: tuple[float, ...] = ()
    """36 values, row-major, [position, rotation], sensor-centred, sensor frame (empty when not valid)."""

    def group(self, name: str) -> GroupView | None:
        return next((g for g in self.groups if g.name == name), None)

    @property
    def lidar_share(self) -> float:
        lidar = self.group("lidar")
        return lidar.share if lidar is not None else 0.0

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
            sigma0_m=c.sigma0_m,
            groups=tuple(
                GroupView(
                    name=g.name,
                    residuals=g.residuals,
                    share=g.share,
                    pose_share=g.pose_share,
                    redundancy=g.redundancy,
                    consistency=g.consistency,
                    translation_information=_vector3(g.translation_information),
                    translation_directions=_directions(g.translation_directions),
                    rotation_information=_vector3(g.rotation_information),
                    rotation_directions=_directions(g.rotation_directions),
                )
                for g in c.groups
            ),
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


@dataclass(frozen=True)
class Segment:
    """One segment of the "pose determined by" bar."""

    name: str
    fraction: float
    color: str


def group_color(name: str, unknown_index: int) -> str:
    """The fixed colour of a known group; else the `unknown_index`-th fallback colour (cycling)."""
    return GROUP_COLORS.get(name, FALLBACK_COLORS[unknown_index % len(FALLBACK_COLORS)])


def pose_segments(scan: ScanView) -> list[Segment]:
    """The fractions of the pose's 6 dimensions each group determines, pose_share / 6, in the scan's group order,
    plus a grey "not determined" segment for what none determines (a degenerate scan: the pose shares then sum to
    the rank's part, below 6).

    pose_share is the pose rows of tr(H^-1 H_s), so the groups' pose shares sum to 6 whenever the pose is determined:
    the split is exact, for any number of groups and any sensor, with no "6 minus the LiDAR" left over. A group that
    constrains only the pose (the LiDAR) has pose_share = share; the IMU groups spread their shares over the pose,
    the velocities and the biases, and only their pose part counts here.
    """
    segments = []
    unknown = 0
    for g in scan.groups:
        color = group_color(g.name, unknown)
        if g.name not in GROUP_COLORS:
            unknown += 1
        segments.append(Segment(g.name, min(max(g.pose_share / POSE_DIMENSIONS, 0.0), 1.0), color))
    rest = 1.0 - sum(s.fraction for s in segments)
    if rest > 1e-3:
        segments.append(Segment("not determined", rest, UNDETERMINED_COLOR))
    return segments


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
        + _row(f"σ0 {_fmt(scan.sigma0_m, 1e3, 1)} mm")
        + _row(
            "consistency "
            + ", ".join(f"{html.escape(g.name)} {g.consistency:.2f}" for g in scan.groups)
            + " (about 1 when the weights fit the data)"
        )
        + _row(f"scan {scan.scan}; scan-to-map, not calibrated", GREY)
    )


def bar_html(view: ConfidenceView) -> str:
    """'Pose determined by': one segment per group (pose_share / 6), with a legend of names and percentages."""
    scan = view.scan
    if scan is None or not scan.valid:
        return ""
    segments = pose_segments(scan)
    bar = "".join(
        f'<div title="{html.escape(s.name)}" style="width:{100 * s.fraction:.1f}%;background:{s.color}"></div>'
        for s in segments
    )
    legend = " · ".join(
        f'<span style="color:{s.color}">■</span> {html.escape(s.name)} {100 * s.fraction:.0f} %' for s in segments
    )
    return (
        _row("Pose determined by")
        + '<div style="display:flex;margin:0.1em 0.75em;height:0.9em;border-radius:0.2em;overflow:hidden">'
        + bar
        + "</div>"
        + _row(legend)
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
