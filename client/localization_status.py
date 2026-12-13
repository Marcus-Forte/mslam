"""The localization part of `GetStatus`, for the viewer's status panel.

`SlamStatus.localization` is absent from a server from before localization (and until the pipeline published its
first status). Then nothing is shown, so an old server looks as before. A new server in the mapping mode shows
`Mode: mapping` only; in localization it shows the mode and the state (Initializing, Tracking, Lost, Waiting for a
pose; the last two highlighted), the last alignment and the fit when there is one.
"""

import html
from dataclasses import dataclass
from typing import Any

from connection import led_row_html
from localization_control import alignment_reason_name
from proto_gen import slam_pb2

BLUE = "#228be6"
GREEN = "#2fb344"
AMBER = "#f59f00"
RED = "#e03131"
ORANGE = "#f76707"

_STATE_LABEL = {
    slam_pb2.LOCALIZATION_STATE_INITIALIZING: ("Initializing", AMBER, False),
    slam_pb2.LOCALIZATION_STATE_TRACKING: ("Tracking", GREEN, False),
    slam_pb2.LOCALIZATION_STATE_LOST: ("Lost", ORANGE, True),
    slam_pb2.LOCALIZATION_STATE_WAITING_FOR_POSE: ("Waiting for pose", RED, True),
}


@dataclass(frozen=True)
class LocalizationView:
    """What the panel shows. `present` is False for a status without a localization part."""

    present: bool = False
    localization: bool = False
    """The server is in the localization mode."""
    state: int = slam_pb2.LOCALIZATION_STATE_UNKNOWN
    alignment_reason: int = slam_pb2.ALIGNMENT_REASON_NONE
    matched_fraction: float = 0.0
    rms_m: float = 0.0
    episode_request_id: int = 0


def view_from_status(status: Any) -> LocalizationView:
    if not status.HasField("localization"):
        return LocalizationView()
    loc = status.localization
    return LocalizationView(
        present=True,
        localization=status.mode == slam_pb2.SLAM_MODE_LOCALIZATION,
        state=loc.state,
        alignment_reason=loc.alignment_reason,
        matched_fraction=loc.alignment_matched_fraction,
        rms_m=loc.alignment_rms_m,
        episode_request_id=loc.episode_request_id,
    )


def mode_html(view: LocalizationView) -> str:
    """The mode and state row; empty for a status without a localization part."""
    if not view.present:
        return ""
    if not view.localization:
        return led_row_html(BLUE, "Mode: mapping")
    label = _STATE_LABEL.get(view.state)
    if label is None:
        return led_row_html(BLUE, "Mode: localization")
    name, color, highlight = label
    text = f"<b>{name}</b>" if highlight else name
    return led_row_html(color, f"Mode: localization, {text}")


def alignment_html(view: LocalizationView) -> str:
    """The last alignment and its fit, when the server is localizing and has aligned a window."""
    if not (view.present and view.localization) or view.alignment_reason == slam_pb2.ALIGNMENT_REASON_NONE:
        return ""
    accepted = view.alignment_reason == slam_pb2.ALIGNMENT_REASON_ACCEPTED
    reason = html.escape(alignment_reason_name(view.alignment_reason).replace("_", " "))
    fit = f", {100.0 * view.matched_fraction:.1f} % matched, RMS {1000.0 * view.rms_m:.1f} mm"
    return led_row_html(GREEN if accepted else RED, f"Last alignment: {reason}{fit}")
