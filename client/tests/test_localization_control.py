"""SetPose and SetMode requests against a fake stub: each way a request can end, and the gRPC errors."""

import unittest

import grpc

from tests.helpers import make_outcome, make_status

from localization_control import (  # noqa: E402
    Outcome,
    PoseHint,
    Progress,
    RequestKind,
    Result,
    evaluate,
    await_outcome,
    send_set_mode,
    send_set_pose,
)
from proto_gen import slam_pb2  # noqa: E402

P = slam_pb2
APPLIED = P.REQUEST_RESULT_APPLIED
SET_POSE = P.REQUEST_KIND_SET_POSE
SET_MODE = P.REQUEST_KIND_SET_MODE
TRACKING = P.LOCALIZATION_STATE_TRACKING
INITIALIZING = P.LOCALIZATION_STATE_INITIALIZING
WAITING = P.LOCALIZATION_STATE_WAITING_FOR_POSE


class FakeRpcError(grpc.RpcError):
    def __init__(self, code: grpc.StatusCode, details: str) -> None:
        super().__init__(details)
        self._code, self._details = code, details

    def code(self) -> grpc.StatusCode:
        return self._code

    def details(self) -> str:
        return self._details


class FakeStub:
    """SetPose and SetMode return `next_id` (or raise `error`); GetStatus answers the statuses in turn, the last one
    from then on (or raises `status_error`)."""

    def __init__(self, statuses: list | None = None, next_id: int = 7) -> None:
        self.statuses = list(statuses or [])
        self.next_id = next_id
        self.error: grpc.RpcError | None = None
        self.status_error: grpc.RpcError | None = None
        self.pose_requests: list = []
        self.mode_requests: list = []
        self.status_calls = 0

    def SetPose(self, request, timeout=None):  # noqa: N802
        if self.error:
            raise self.error
        self.pose_requests.append(request)
        return slam_pb2.SetPoseReply(request_id=self.next_id)

    def SetMode(self, request, timeout=None):  # noqa: N802
        if self.error:
            raise self.error
        self.mode_requests.append(request)
        return slam_pb2.SetModeReply(request_id=self.next_id)

    def GetStatus(self, request, timeout=None):  # noqa: N802
        self.status_calls += 1
        if self.status_error:
            raise self.status_error
        return self.statuses.pop(0) if len(self.statuses) > 1 else self.statuses[0]


class Clock:
    """A clock the fake sleep advances, so a timeout test takes no time."""

    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


def follow(stub: FakeStub, kind: RequestKind, sent: int | Outcome, timeout: float, **kwargs):
    """What the tools do with what `send_*` returned; `(request id, outcome)`, id 0 when the call itself failed."""
    if isinstance(sent, Outcome):
        return 0, sent
    clock = Clock()
    outcome = await_outcome(
        stub, kind, sent, timeout=timeout, poll_interval=0.5, sleep=clock.sleep, clock=clock, **kwargs
    )
    return sent, outcome


def run_pose(stub: FakeStub, timeout: float = 10.0, **kwargs):
    hint = PoseHint(x=1.0, y=2.0, heading_rad=0.5)
    return follow(stub, RequestKind.SET_POSE, send_set_pose(stub, hint), timeout, **kwargs)


def run_mode(stub: FakeStub, mode: str = "localization", timeout: float = 10.0):
    return follow(stub, RequestKind.SET_MODE, send_set_mode(stub, mode), timeout)


class SendTest(unittest.TestCase):
    def test_the_hint_goes_on_the_wire_in_si_units_and_z_is_optional(self) -> None:
        stub = FakeStub()
        self.assertEqual(
            send_set_pose(stub, PoseHint(1.5, -2.0, 0.5, z=0.25, position_sigma_m=0.3, heading_sigma_rad=0.2)), 7
        )
        request = stub.pose_requests[0]
        self.assertEqual((request.x, request.y, request.z, request.heading), (1.5, -2.0, 0.25, 0.5))
        self.assertEqual((request.position_sigma_m, request.heading_sigma_rad), (0.3, 0.2))
        self.assertTrue(request.HasField("z"))
        send_set_pose(stub, PoseHint(0.0, 0.0, 0.0))
        self.assertFalse(stub.pose_requests[1].HasField("z"))
        self.assertEqual(stub.pose_requests[1].position_sigma_m, 0.5)
        self.assertEqual(stub.pose_requests[1].heading_sigma_rad, 0.26)

    def test_the_mode_names_map_to_the_enum(self) -> None:
        stub = FakeStub()
        send_set_mode(stub, "mapping")
        send_set_mode(stub, "localization")
        self.assertEqual([r.mode for r in stub.mode_requests], [P.SLAM_MODE_MAPPING, P.SLAM_MODE_LOCALIZATION])
        with self.assertRaises(ValueError):
            send_set_mode(stub, "walking")


class GrpcErrorTest(unittest.TestCase):
    def test_each_error_of_the_call_is_an_error_outcome_with_its_details(self) -> None:
        for code, details, exit_code in (
            (grpc.StatusCode.INVALID_ARGUMENT, "SetPose: every value must be finite", 1),
            (grpc.StatusCode.FAILED_PRECONDITION, "SetPose needs the localization mode", 1),
            (grpc.StatusCode.UNAVAILABLE, "no SLAM loop is attached to the server yet", 1),
            (grpc.StatusCode.UNAVAILABLE, "failed to connect to all addresses", 2),
            (grpc.StatusCode.DEADLINE_EXCEEDED, "Deadline Exceeded", 2),
        ):
            for runner in (run_pose, run_mode):
                stub = FakeStub()
                stub.error = FakeRpcError(code, details)
                request_id, outcome = runner(stub)
                self.assertEqual(request_id, 0)
                self.assertIs(outcome.result, Result.ERROR)
                self.assertIs(outcome.code, code)
                self.assertIn(details, outcome.reason)
                self.assertIn(code.name, outcome.reason)
                self.assertEqual(outcome.exit_code(), exit_code, (code, details))
                self.assertEqual(stub.status_calls, 0)

    def test_a_status_that_cannot_be_read_ends_the_wait_with_a_connection_error(self) -> None:
        stub = FakeStub([make_status()])
        stub.status_error = FakeRpcError(grpc.StatusCode.UNAVAILABLE, "Socket closed")
        request_id, outcome = run_pose(stub)
        self.assertEqual(request_id, 7)
        self.assertIs(outcome.result, Result.ERROR)
        self.assertEqual(outcome.exit_code(), 2)


class SetPoseOutcomeTest(unittest.TestCase):
    def test_accepted_when_its_episode_is_tracking_with_an_accepted_alignment(self) -> None:
        applied = [make_outcome(7, SET_POSE, APPLIED)]
        stub = FakeStub(
            [
                make_status(INITIALIZING, episode=0),  # not applied yet
                make_status(INITIALIZING, episode=7, recent=applied),  # applied, collecting the window
                make_status(
                    TRACKING,
                    episode=7,
                    recent=applied,
                    alignment_reason=P.ALIGNMENT_REASON_ACCEPTED,
                    matched=0.997,
                    rms_m=0.006,
                    attempts=1,
                ),
            ]
        )
        progress: list[Progress] = []
        request_id, outcome = run_pose(stub, on_progress=progress.append)
        self.assertEqual(request_id, 7)
        self.assertIs(outcome.result, Result.ACCEPTED)
        self.assertEqual(outcome.exit_code(), 0)
        self.assertIn("tracking", outcome.reason)
        self.assertIn("99.7 %", outcome.reason)
        self.assertEqual([p.applied for p in progress], [False, True])
        self.assertEqual(stub.status_calls, 3)

    def test_rejected_when_the_episode_ends_waiting_for_a_pose_with_the_alignment_reason(self) -> None:
        applied = [make_outcome(7, SET_POSE, APPLIED)]
        stub = FakeStub(
            [
                make_status(
                    INITIALIZING,
                    episode=7,
                    recent=applied,
                    alignment_reason=P.ALIGNMENT_REASON_HIGH_RMS,
                    attempts=2,
                ),  # a window was rejected, the server tries again: not an outcome yet
                make_status(
                    WAITING,
                    episode=7,
                    recent=applied,
                    alignment_reason=P.ALIGNMENT_REASON_HIGH_RMS,
                    matched=0.91,
                    rms_m=0.05,
                    attempts=3,
                ),
            ]
        )
        _, outcome = run_pose(stub)
        self.assertIs(outcome.result, Result.REJECTED)
        self.assertEqual(outcome.exit_code(), 1)
        self.assertIn("high_rms", outcome.reason)
        self.assertEqual(stub.status_calls, 2)

    def test_lost_after_an_accepted_alignment_is_still_accepted(self) -> None:
        applied = [make_outcome(7, SET_POSE, APPLIED)]
        stub = FakeStub(
            [
                make_status(
                    P.LOCALIZATION_STATE_LOST, episode=7, recent=applied, alignment_reason=P.ALIGNMENT_REASON_ACCEPTED
                )
            ]
        )
        self.assertIs(run_pose(stub)[1].result, Result.ACCEPTED)

    def test_a_stale_alignment_of_an_earlier_episode_is_not_its_outcome(self) -> None:
        # Tracking from the previous episode, an accepted alignment from before: the request is not applied yet.
        stub = FakeStub([make_status(TRACKING, episode=0, alignment_reason=P.ALIGNMENT_REASON_ACCEPTED)])
        _, outcome = run_pose(stub, timeout=2.0)
        self.assertIs(outcome.result, Result.TIMEOUT)

    def test_refused_with_the_reason(self) -> None:
        refused = [make_outcome(7, SET_POSE, P.REQUEST_RESULT_REFUSED, "set_pose needs the localization mode")]
        _, outcome = run_pose(FakeStub([make_status(recent=refused, mode=P.SLAM_MODE_MAPPING)]))
        self.assertIs(outcome.result, Result.REFUSED)
        self.assertEqual(outcome.reason, "set_pose needs the localization mode")
        self.assertEqual(outcome.exit_code(), 1)

    def test_superseded_by_a_newer_request(self) -> None:
        superseded = [
            make_outcome(7, SET_POSE, P.REQUEST_RESULT_SUPERSEDED, "replaced by a newer request"),
            make_outcome(9, SET_POSE, APPLIED),
        ]
        _, outcome = run_pose(FakeStub([make_status(episode=9, recent=superseded)]))
        self.assertIs(outcome.result, Result.SUPERSEDED)
        self.assertEqual(outcome.exit_code(), 1)

    def test_applied_but_replaced_before_it_ended(self) -> None:
        applied = [make_outcome(7, SET_POSE, APPLIED), make_outcome(9, SET_POSE, APPLIED)]
        _, outcome = run_pose(FakeStub([make_status(episode=9, recent=applied)]))
        self.assertIs(outcome.result, Result.SUPERSEDED)
        self.assertIn("request 9", outcome.reason)

    def test_applied_and_then_a_reset_or_a_switch_ended_the_episode(self) -> None:
        applied = [make_outcome(7, SET_POSE, APPLIED)]
        _, outcome = run_pose(FakeStub([make_status(episode=0, recent=applied)]))
        self.assertIs(outcome.result, Result.SUPERSEDED)
        left = FakeStub(
            [make_status(P.LOCALIZATION_STATE_UNKNOWN, mode=P.SLAM_MODE_MAPPING, episode=7, recent=applied)]
        )
        self.assertIn("left the localization mode", run_pose(left)[1].reason)

    def test_an_outcome_that_aged_out_of_the_recent_list_is_superseded(self) -> None:
        newer = [make_outcome(20 + i, SET_MODE, APPLIED) for i in range(8)]
        _, outcome = run_pose(FakeStub([make_status(episode=27, recent=newer)]))
        self.assertIs(outcome.result, Result.SUPERSEDED)

    def test_timeout_with_the_last_progress(self) -> None:
        applied = [make_outcome(7, SET_POSE, APPLIED)]
        stub = FakeStub([make_status(INITIALIZING, episode=7, recent=applied, attempts=1)])
        _, outcome = run_pose(stub, timeout=3.0)
        self.assertIs(outcome.result, Result.TIMEOUT)
        self.assertEqual(outcome.exit_code(), 2)
        self.assertIn("no outcome in 3 s", outcome.reason)
        self.assertIn("initializing", outcome.reason)
        # About 2 Hz: 6 polls in 3 s, plus the first.
        self.assertEqual(stub.status_calls, 7)

    def test_a_status_without_a_localization_part_never_ends_it(self) -> None:
        stub = FakeStub([slam_pb2.SlamStatus()])
        _, outcome = run_pose(stub, timeout=1.0)
        self.assertIs(outcome.result, Result.TIMEOUT)


class SetModeOutcomeTest(unittest.TestCase):
    def outcome_for(self, result: int, reason: str = "") -> Outcome:
        recent = [make_outcome(7, SET_MODE, result, reason)]
        return run_mode(FakeStub([make_status(recent=recent)]))[1]

    def test_applied(self) -> None:
        outcome = self.outcome_for(APPLIED)
        self.assertIs(outcome.result, Result.APPLIED)
        self.assertEqual(outcome.exit_code(), 0)

    def test_no_op(self) -> None:
        outcome = self.outcome_for(P.REQUEST_RESULT_NO_OP)
        self.assertIs(outcome.result, Result.NO_OP)
        self.assertEqual(outcome.exit_code(), 0)

    def test_refused_with_the_reason(self) -> None:
        outcome = self.outcome_for(P.REQUEST_RESULT_REFUSED, "the map is still seeding (the first scans)")
        self.assertIs(outcome.result, Result.REFUSED)
        self.assertEqual(outcome.reason, "the map is still seeding (the first scans)")
        self.assertEqual(outcome.exit_code(), 1)

    def test_superseded(self) -> None:
        outcome = self.outcome_for(P.REQUEST_RESULT_SUPERSEDED, "replaced")
        self.assertIs(outcome.result, Result.SUPERSEDED)
        self.assertEqual(outcome.exit_code(), 1)

    def test_pending_until_the_status_shows_it_then_timeout(self) -> None:
        stub = FakeStub([make_status(recent=[make_outcome(3, SET_MODE, APPLIED)])])  # another request's
        request_id, outcome = run_mode(stub, timeout=1.5)
        self.assertEqual(request_id, 7)
        self.assertIs(outcome.result, Result.TIMEOUT)
        self.assertEqual(outcome.exit_code(), 2)

    def test_the_outcome_is_found_in_a_list_with_other_requests(self) -> None:
        recent = [
            make_outcome(5, SET_POSE, APPLIED),
            make_outcome(7, SET_MODE, P.REQUEST_RESULT_NO_OP),
            make_outcome(8, SET_POSE, P.REQUEST_RESULT_REFUSED, "x"),
        ]
        self.assertIs(run_mode(FakeStub([make_status(recent=recent)]))[1].result, Result.NO_OP)


class EvaluateTest(unittest.TestCase):
    def test_a_status_without_localization_is_no_progress(self) -> None:
        self.assertEqual(evaluate(slam_pb2.SlamStatus(), RequestKind.SET_MODE, 1), Progress())


if __name__ == "__main__":
    unittest.main()
