"""SetPose and SetMode: send a request, then follow its outcome through `GetStatus`.

Both RPCs return at once with a request id (`grpc/slam.proto`). The SLAM thread applies the request between two
scans and tells the outcome through the localization status, under that id: applied, no-op, refused with a reason,
or superseded by a newer request. For `SetPose` the alignment itself is judged later still: once the status'
`episode_request_id` is the request id, the episode ends accepted (Tracking) or rejected (WaitingForPose after the
server's attempts, with the alignment reason).

This module is what the two command-line tools (`tools/set_pose.py`, `tools/set_mode.py`) and the viewer share. It
has no viser; the stub is whatever has `SetPose`, `SetMode` and `GetStatus` (a fake in the tests).
"""

import sys
import time
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Any

import grpc

PROTO_GEN_DIR = Path(__file__).resolve().parent / "proto_gen"
if str(PROTO_GEN_DIR) not in sys.path:
    sys.path.insert(0, str(PROTO_GEN_DIR))

from proto_gen import slam_pb2  # noqa: E402

DEFAULT_POSITION_SIGMA_M = 0.5
DEFAULT_HEADING_SIGMA_RAD = 0.26
"""The config's `localization.initial_position_sigma` and `initial_heading_sigma` (include/mslam/config/IConfig.hh)."""

RPC_TIMEOUT_SEC = 5.0
POLL_INTERVAL_SEC = 0.5
DEFAULT_TIMEOUT_SEC = 30.0


class RequestKind(Enum):
    SET_POSE = "set_pose"
    SET_MODE = "set_mode"


class Result(Enum):
    ACCEPTED = "accepted"  # SetPose: the hint was taken and the alignment accepted it (Tracking)
    REJECTED = "rejected"  # SetPose: the hint was taken, the alignment found nothing it accepts (WaitingForPose)
    APPLIED = "applied"  # SetMode switched
    NO_OP = "no-op"  # SetMode: already in that mode
    REFUSED = "refused"  # the SLAM thread refused it, with a reason
    SUPERSEDED = "superseded"  # a newer request (or a reset, a switch) took its place
    TIMEOUT = "timeout"  # no outcome within the time given
    ERROR = "error"  # the call itself failed (gRPC status), or the status could not be read

    @property
    def success(self) -> bool:
        return self in (Result.ACCEPTED, Result.APPLIED, Result.NO_OP)


@dataclass(frozen=True)
class Outcome:
    result: Result
    request_id: int = 0
    reason: str = ""
    code: grpc.StatusCode | None = None
    """For ERROR: the gRPC status code, when there is one."""
    connection: bool = False
    """For ERROR: the server could not be reached (as opposed to an answer of the server)."""

    def text(self) -> str:
        who = f"request {self.request_id}" if self.request_id else "request"
        detail = f": {self.reason}" if self.reason else ""
        return f"{who} {self.result.value}{detail}"

    def exit_code(self) -> int:
        """0 success, 1 rejected, refused, superseded or a gRPC error answer, 2 timeout or connection error."""
        if self.result.success:
            return 0
        if self.result is Result.TIMEOUT:
            return 2
        if self.result is Result.ERROR and self.connection:
            return 2
        return 1


@dataclass(frozen=True)
class PoseHint:
    """The hint of `SetPose`, in the units of the wire: metres and radians. `z` None leaves it out (the server keeps
    the current z)."""

    x: float
    y: float
    heading_rad: float
    z: float | None = None
    position_sigma_m: float = DEFAULT_POSITION_SIGMA_M
    heading_sigma_rad: float = DEFAULT_HEADING_SIGMA_RAD

    def to_proto(self) -> Any:
        request = slam_pb2.SetPoseRequest(
            x=self.x,
            y=self.y,
            heading=self.heading_rad,
            position_sigma_m=self.position_sigma_m,
            heading_sigma_rad=self.heading_sigma_rad,
        )
        if self.z is not None:
            request.z = self.z
        return request


MODE_NAMES = {"mapping": slam_pb2.SLAM_MODE_MAPPING, "localization": slam_pb2.SLAM_MODE_LOCALIZATION}


def _enum_name(enum_type: Any, value: int, prefix: str) -> str:
    try:
        return enum_type.Name(value).removeprefix(prefix).lower()
    except ValueError:
        return f"unknown({value})"


def alignment_reason_name(value: int) -> str:
    """`high_rms`, `accepted`, ... for an `AlignmentReason`; `none` before the first window."""
    return _enum_name(slam_pb2.AlignmentReason, value, "ALIGNMENT_REASON_")


def state_name(value: int) -> str:
    """`initializing`, `tracking`, `lost`, `waiting_for_pose`, or `unknown`."""
    return _enum_name(slam_pb2.LocalizationState, value, "LOCALIZATION_STATE_")


# --- Sending ------------------------------------------------------------------------------------------------------


SERVER_NOT_READY_DETAILS = "no SLAM loop is attached"
"""The server's own UNAVAILABLE (SlamServer.cc, `noControl`): the server answered, its SLAM loop is not up yet. Any
other UNAVAILABLE is gRPC failing to reach the server."""


def _error(exc: grpc.RpcError, what: str) -> Outcome:
    code = exc.code() if hasattr(exc, "code") else None
    details = exc.details() if hasattr(exc, "details") else str(exc)
    name = code.name if code is not None else "error"
    unreachable = code in (None, grpc.StatusCode.DEADLINE_EXCEEDED) or (
        code is grpc.StatusCode.UNAVAILABLE and SERVER_NOT_READY_DETAILS not in (details or "")
    )
    return Outcome(Result.ERROR, reason=f"{what} failed: {name}: {details}", code=code, connection=unreachable)


def send_set_pose(stub: Any, hint: PoseHint, rpc_timeout: float = RPC_TIMEOUT_SEC) -> int | Outcome:
    """Sends `SetPose`; the request id, or the ERROR outcome of a failed call (UNAVAILABLE, INVALID_ARGUMENT,
    FAILED_PRECONDITION or a connection error)."""
    try:
        return stub.SetPose(hint.to_proto(), timeout=rpc_timeout).request_id
    except grpc.RpcError as exc:
        return _error(exc, "SetPose")


def send_set_mode(stub: Any, mode: str, rpc_timeout: float = RPC_TIMEOUT_SEC) -> int | Outcome:
    """Sends `SetMode` for "mapping" or "localization"; the request id or the ERROR outcome of a failed call."""
    if mode not in MODE_NAMES:
        raise ValueError(f"mode must be one of {sorted(MODE_NAMES)}, not {mode!r}")
    try:
        return stub.SetMode(slam_pb2.SetModeRequest(mode=MODE_NAMES[mode]), timeout=rpc_timeout).request_id
    except grpc.RpcError as exc:
        return _error(exc, "SetMode")


# --- Reading the outcome ------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Progress:
    """What the status shows while a request has no outcome yet, for a progress line."""

    state: str = "unknown"
    attempts: int = 0
    alignment_reason: str = "none"
    applied: bool = False
    """The SLAM thread has taken the request (SetPose: the new initialization is running)."""

    def text(self) -> str:
        if not self.applied:
            return "waiting for the SLAM thread to apply the request"
        parts = [f"state {self.state}"]
        if self.attempts:
            parts.append(f"{self.attempts} window(s) aligned, last: {self.alignment_reason}")
        return ", ".join(parts)


def _find(localization: Any, request_id: int) -> Any | None:
    for outcome in localization.recent_requests:
        if outcome.request_id == request_id:
            return outcome
    if localization.last_request.request_id == request_id:
        return localization.last_request
    return None


def evaluate(status: Any, kind: RequestKind, request_id: int) -> Outcome | Progress:
    """The outcome of request `request_id` in a `SlamStatus`, or the `Progress` while it has none.

    A status without a localization part (a server from before it, or one that has not published a status yet)
    is no outcome and no progress."""
    if not status.HasField("localization"):
        return Progress()
    loc = status.localization
    ended = _find(loc, request_id)
    if ended is None:
        recent = loc.recent_requests
        if len(recent) >= 8 and request_id < min(o.request_id for o in recent):
            return Outcome(
                Result.SUPERSEDED, request_id, "its outcome is no longer in the status (newer requests ended first)"
            )
        return Progress(state_name(loc.state))
    if ended.result == slam_pb2.REQUEST_RESULT_SUPERSEDED:
        return Outcome(Result.SUPERSEDED, request_id, ended.reason)
    if ended.result == slam_pb2.REQUEST_RESULT_REFUSED:
        return Outcome(Result.REFUSED, request_id, ended.reason)
    if ended.result == slam_pb2.REQUEST_RESULT_NO_OP:
        return Outcome(Result.NO_OP, request_id, ended.reason)
    if kind is RequestKind.SET_MODE:
        return Outcome(Result.APPLIED, request_id, ended.reason)

    # SetPose, taken: its hint is the episode until something else replaces it.
    progress = Progress(state_name(loc.state), loc.attempts, alignment_reason_name(loc.alignment_reason), applied=True)
    if loc.state == slam_pb2.LOCALIZATION_STATE_UNKNOWN:
        return Outcome(Result.SUPERSEDED, request_id, "the server left the localization mode")
    if loc.episode_request_id != request_id:
        return Outcome(
            Result.SUPERSEDED,
            request_id,
            f"its initialization was replaced (episode of request {loc.episode_request_id})"
            if loc.episode_request_id
            else "its initialization was replaced (a reset or a mode switch)",
        )
    if loc.state == slam_pb2.LOCALIZATION_STATE_WAITING_FOR_POSE:
        reason = alignment_reason_name(loc.alignment_reason)
        return Outcome(
            Result.REJECTED,
            request_id,
            f"{reason} (matched {100.0 * loc.alignment_matched_fraction:.1f} %, "
            f"RMS {1000.0 * loc.alignment_rms_m:.1f} mm)"
            if loc.alignment_reason != slam_pb2.ALIGNMENT_REASON_NONE
            else "no alignment ran",
        )
    if loc.state in (slam_pb2.LOCALIZATION_STATE_TRACKING, slam_pb2.LOCALIZATION_STATE_LOST) and (
        loc.alignment_reason == slam_pb2.ALIGNMENT_REASON_ACCEPTED
    ):
        return Outcome(
            Result.ACCEPTED,
            request_id,
            f"{state_name(loc.state)} (matched {100.0 * loc.alignment_matched_fraction:.1f} %, "
            f"RMS {1000.0 * loc.alignment_rms_m:.1f} mm)",
        )
    return progress


def await_outcome(
    stub: Any,
    kind: RequestKind,
    request_id: int,
    timeout: float = DEFAULT_TIMEOUT_SEC,
    poll_interval: float = POLL_INTERVAL_SEC,
    rpc_timeout: float = RPC_TIMEOUT_SEC,
    on_progress: Callable[[Progress], None] | None = None,
    sleep: Callable[[float], None] = time.sleep,
    clock: Callable[[], float] = time.monotonic,
) -> Outcome:
    """Polls `GetStatus` until request `request_id` has an outcome or `timeout` seconds pass (TIMEOUT). A failed
    `GetStatus` ends it with the ERROR outcome (connection lost)."""
    deadline = clock() + timeout
    last: Progress | None = None
    while True:
        try:
            status = stub.GetStatus(slam_pb2.Empty(), timeout=rpc_timeout)
        except grpc.RpcError as exc:
            return _error(exc, "GetStatus")
        found = evaluate(status, kind, request_id)
        if isinstance(found, Outcome):
            return found
        if on_progress is not None and found != last:
            on_progress(found)
        last = found
        if clock() >= deadline:
            seen = f" (last seen: {found.text()})" if found.applied else ""
            return Outcome(Result.TIMEOUT, request_id, f"no outcome in {timeout:g} s{seen}")
        sleep(poll_interval)


def run_set_pose(stub: Any, hint: PoseHint, timeout: float = DEFAULT_TIMEOUT_SEC, **kwargs: Any) -> tuple[int, Outcome]:
    """Sends `SetPose` and waits for its outcome; `(request id, outcome)`, id 0 when the call itself failed."""
    sent = send_set_pose(stub, hint)
    if isinstance(sent, Outcome):
        return 0, sent
    return sent, await_outcome(stub, RequestKind.SET_POSE, sent, timeout, **kwargs)


def run_set_mode(stub: Any, mode: str, timeout: float = DEFAULT_TIMEOUT_SEC, **kwargs: Any) -> tuple[int, Outcome]:
    """Sends `SetMode` and waits for its outcome; `(request id, outcome)`, id 0 when the call itself failed."""
    sent = send_set_mode(stub, mode)
    if isinstance(sent, Outcome):
        return 0, sent
    return sent, await_outcome(stub, RequestKind.SET_MODE, sent, timeout, **kwargs)
