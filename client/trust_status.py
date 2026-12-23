"""Trust row: how far the pose of the latest registered scan can be trusted (`SlamStatus.trust`). No viser here.

The sigmas are one standard deviation in the worst direction: how tightly the scan fixes the pose on the map, which is
taken as exact (readme, "Trust in the pose"). `status.trust` is absent from an older server and while there is no
registered pose to trust (before the first registered scan, after a reset, in localization unless Tracking); then there
is no row.

States:

* green: the sigmas.
* amber, low: the recent scans see too little structure around the sensor (`poorly_constrained`).
* grey: a sigma is infinite (the scan leaves a direction free or matched nothing) and the server has not yet called the
  pose poorly constrained; it reads "unknown".
* no row: no `trust` in the status, or the SLAM server is unreachable.
"""

import html
import math
from dataclasses import dataclass
from typing import Any

from led import AMBER, GREEN, GREY, led_row_html

HINT = "One standard deviation in the worst direction: how tightly the last scan fixes the pose on the map."
MM_LIMIT_M = 1.0
"""A position sigma below this is shown in mm, else in m."""
MRAD_LIMIT_RAD = 0.1
"""A rotation sigma below this is shown in mrad, else in degrees."""


@dataclass(frozen=True)
class TrustView:
    """What the row shows. `present` is False for a status without a trust part."""

    present: bool = False
    position_sigma_m: float = 0.0
    rotation_sigma_rad: float = 0.0
    poorly_constrained: bool = False


def view_from_status(status: Any) -> TrustView:
    if not status.HasField("trust"):
        return TrustView()
    trust = status.trust
    return TrustView(True, trust.position_sigma_m, trust.rotation_sigma_rad, trust.poorly_constrained)


def _number(value: float) -> str:
    """About two significant digits, without an exponent for the values a sigma takes."""
    if value >= 9.95:
        return f"{value:.0f}"
    if value >= 0.095:
        return f"{value:.1f}"
    return f"{value:.2g}"


def position_text(sigma_m: float) -> str:
    if not math.isfinite(sigma_m):
        return "unknown"
    if sigma_m < MM_LIMIT_M:
        return f"±{_number(1e3 * sigma_m)} mm"
    return f"±{_number(sigma_m)} m"


def rotation_text(sigma_rad: float) -> str:
    if not math.isfinite(sigma_rad):
        return "unknown"
    if sigma_rad < MRAD_LIMIT_RAD:
        return f"±{_number(1e3 * sigma_rad)} mrad"
    return f"±{_number(math.degrees(sigma_rad))}°"


def trust_html(view: TrustView) -> str:
    """The status row, with `HINT` as its tooltip; an empty string when there is nothing to report."""
    if not view.present:
        return ""
    sigmas = f"position {position_text(view.position_sigma_m)}, rotation {rotation_text(view.rotation_sigma_rad)}"
    if view.poorly_constrained:
        color, text = AMBER, f"low, too little structure around the sensor ({sigmas})"
    else:
        finite = math.isfinite(view.position_sigma_m) and math.isfinite(view.rotation_sigma_rad)
        color, text = GREEN if finite else GREY, sigmas
    # viser's HTML element takes no hint, so the tooltip is the browser's own.
    return f'<div title="{html.escape(HINT)}">{led_row_html(color, f"Trust: {text}")}</div>'
