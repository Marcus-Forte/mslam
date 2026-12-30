"""Run row: the run that is going on, or else the last one (`SlamStatus.run`). No viser here.

`status.run` is absent from an older server. Then, and while the SLAM server is unreachable, there is no line. The
state is the server's, whichever client asked for the run.

The line: "Running: <folder>" (green dot), "Running, will not be saved: <reason>" (amber dot), "Saving <folder>" or
"Stopping" (grey), "Saved <folder>" (green, or amber with what is missing), "Not saved: <reason>" (red), and nothing
before the first run.
"""

import html
from dataclasses import dataclass
from typing import Any

import grpc

from led import AMBER, GREEN, led_row_html, line_html, outcome_html
from proto_gen import slam_pb2


@dataclass(frozen=True)
class RunView:
    """What the run controls show. `present` is False for a status without a run part."""

    present: bool = False
    state: int = slam_pb2.RUN_STATE_STOPPED
    folder: str = ""
    raw_data: bool = False
    message: str = ""


def view_from_status(status: Any) -> RunView:
    if not status.HasField("run"):
        return RunView()
    run = status.run
    return RunView(True, run.state, run.folder, run.raw_data, run.message)


def failure_reason(exc: grpc.RpcError) -> str:
    """Why `Start` or `Stop` failed: the server's words when it refused, a plain sentence when it did not answer."""
    if exc.code() in (grpc.StatusCode.UNAVAILABLE, grpc.StatusCode.DEADLINE_EXCEEDED):
        return "no answer from the SLAM server"
    return exc.details() or exc.code().name


def run_html(view: RunView) -> str:
    """The line under the run controls; an empty string when there is nothing to report."""
    if not view.present:
        return ""
    if view.state == slam_pb2.RUN_STATE_RUNNING:
        if view.folder:
            return led_row_html(GREEN, html.escape(f"Running: {view.folder}"))
        return led_row_html(AMBER, html.escape(f"Running, will not be saved: {view.message}"))
    if view.state == slam_pb2.RUN_STATE_SAVING:
        return outcome_html(f"Saving {view.folder}" if view.folder else "Stopping", None)
    if view.state == slam_pb2.RUN_STATE_SAVED:
        if view.message:
            return line_html(f"Saved {view.folder}: {view.message}", AMBER)
        return outcome_html(f"Saved {view.folder}", True)
    if view.state == slam_pb2.RUN_STATE_FAILED:
        return outcome_html(f"Not saved: {view.message}", False)
    return ""
