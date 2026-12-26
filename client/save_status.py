"""Save row: the last save of the run a client asked for (`SlamStatus.save`). No viser here.

`status.save` is absent from a server without `runs_folder` and from an older one; then, and while the SLAM server is
unreachable, there is no "Save run" button and no line. The status holds the last save ANY client asked for.

The line: nothing before the first save, "Saving <folder>" (grey), "Saved <folder>" (green) or
"Save failed: <reason>" (red).
"""

from dataclasses import dataclass
from enum import Enum
from typing import Any

import grpc

from led import outcome_html
from proto_gen import slam_pb2


class SaveState(Enum):
    NONE = "none"
    SAVING = "saving"
    SAVED = "saved"
    FAILED = "failed"


_STATES = {
    slam_pb2.SAVE_STATE_SAVING: SaveState.SAVING,
    slam_pb2.SAVE_STATE_SAVED: SaveState.SAVED,
    slam_pb2.SAVE_STATE_FAILED: SaveState.FAILED,
}


@dataclass(frozen=True)
class SaveView:
    """What the button and its line show. `present` is False for a status without a save part."""

    present: bool = False
    state: SaveState = SaveState.NONE
    folder: str = ""
    error: str = ""


def view_from_status(status: Any) -> SaveView:
    if not status.HasField("save"):
        return SaveView()
    save = status.save
    return SaveView(True, _STATES.get(save.state, SaveState.NONE), save.folder, save.error)


def failure_reason(exc: grpc.RpcError) -> str:
    """Why `SaveRun` failed: the server's words when it refused, a plain sentence when it did not answer."""
    if exc.code() in (grpc.StatusCode.UNAVAILABLE, grpc.StatusCode.DEADLINE_EXCEEDED):
        return "no answer from the SLAM server"
    return exc.details() or exc.code().name


def save_html(view: SaveView) -> str:
    """The line under the button; an empty string when there is nothing to report."""
    if view.state is SaveState.SAVING:
        return outcome_html(f"Saving {view.folder}", None)
    if view.state is SaveState.SAVED:
        return outcome_html(f"Saved {view.folder}", True)
    if view.state is SaveState.FAILED:
        return outcome_html(f"Save failed: {view.error}", False)
    return ""
