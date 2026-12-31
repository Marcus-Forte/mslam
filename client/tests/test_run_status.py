"""Run row: the status view (and an absent run), the line, the reason of a refused request, and the status monitor's
callback, also the forced report after a request."""

import unittest

import grpc

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

from led import AMBER, GREEN, GREY, RED  # noqa: E402
from proto_gen import slam_pb2  # noqa: E402
from run_status import RunView, failure_reason, run_html, view_from_status  # noqa: E402
from sensor_status import SensorStatusMonitor  # noqa: E402

STOPPED = slam_pb2.RUN_STATE_STOPPED
RUNNING = slam_pb2.RUN_STATE_RUNNING
SAVING = slam_pb2.RUN_STATE_SAVING
SAVED = slam_pb2.RUN_STATE_SAVED
FAILED = slam_pb2.RUN_STATE_FAILED


def status_with_run(state: int, folder: str = "", raw_data: bool = False, message: str = "") -> slam_pb2.SlamStatus:
    status = slam_pb2.SlamStatus()
    status.run.state = state
    status.run.folder = folder
    status.run.raw_data = raw_data
    status.run.message = message
    return status


class Failure(grpc.RpcError):
    def __init__(self, code: grpc.StatusCode, details: str = "") -> None:
        self._code, self._details = code, details

    def code(self) -> grpc.StatusCode:
        return self._code

    def details(self) -> str:
        return self._details


class ViewTest(unittest.TestCase):
    def test_a_status_without_run_is_absent(self) -> None:
        self.assertEqual(view_from_status(slam_pb2.SlamStatus()), RunView())

    def test_a_run_part_of_all_zeros_is_still_present(self) -> None:
        status = slam_pb2.SlamStatus()
        status.run.SetInParent()
        self.assertEqual(view_from_status(status), RunView(True))

    def test_every_field_is_read(self) -> None:
        view = view_from_status(status_with_run(SAVED, "f", True, "m"))
        self.assertEqual(view, RunView(True, SAVED, "f", True, "m"))


class LineTest(unittest.TestCase):
    def test_nothing_without_a_run(self) -> None:
        self.assertEqual(run_html(RunView()), "")
        self.assertEqual(run_html(RunView(True, STOPPED)), "")

    def test_each_state_has_its_line_and_colour(self) -> None:
        for view, text, colour in (
            (RunView(True, RUNNING, "f"), ">Running: f<", f"background:{GREEN}"),
            (RunView(True, RUNNING, message="no folder"), ">Running, will not be saved: no folder<", AMBER),
            (RunView(True, SAVING, "f"), ">Saving f<", f"color:{GREY}"),
            (RunView(True, SAVING), ">Stopping<", f"color:{GREY}"),
            (RunView(True, SAVED, "f"), ">Saved f<", f"color:{GREEN}"),
            (RunView(True, SAVED, "f", message="3 lost"), ">Saved f: 3 lost<", f"color:{AMBER}"),
            (RunView(True, FAILED, "f", message="no pose"), ">Not saved: no pose<", f"color:{RED}"),
        ):
            line = run_html(view)
            self.assertIn(text, line)
            self.assertIn(colour, line)

    def test_server_text_is_escaped(self) -> None:
        for view in (
            RunView(True, RUNNING, "<b>"),
            RunView(True, RUNNING, message="<b>"),
            RunView(True, SAVING, "<b>"),
            RunView(True, SAVED, "<b>"),
            RunView(True, SAVED, "f", message="<b>"),
            RunView(True, FAILED, message="<b>"),
        ):
            self.assertIn("&lt;b&gt;", run_html(view))
            self.assertNotIn("<b>", run_html(view))


class FailureReasonTest(unittest.TestCase):
    def test_a_refusal_is_in_the_servers_words(self) -> None:
        exc = Failure(grpc.StatusCode.FAILED_PRECONDITION, "a run is going on")
        self.assertEqual(failure_reason(exc), "a run is going on")

    def test_no_answer_is_said_plainly(self) -> None:
        for code in (grpc.StatusCode.UNAVAILABLE, grpc.StatusCode.DEADLINE_EXCEEDED):
            self.assertEqual(failure_reason(Failure(code, "long text")), "no answer from the SLAM server")

    def test_an_error_without_details_gives_its_code(self) -> None:
        self.assertEqual(failure_reason(Failure(grpc.StatusCode.UNKNOWN)), "UNKNOWN")


class MonitorTest(unittest.TestCase):
    def test_reports_the_run_its_changes_and_its_disappearance(self) -> None:
        running = status_with_run(RUNNING, "f")
        answers = [status_with_run(STOPPED), running, running, status_with_run(SAVED, "f")]

        class Stub:
            def GetStatus(self, request, timeout=None):  # noqa: N802
                if not answers:
                    raise Failure(grpc.StatusCode.UNAVAILABLE)
                return answers.pop(0)

        views: list[RunView] = []
        monitor = SensorStatusMonitor(Stub(), lambda state, address: None, on_run=views.append)
        polls = iter([False] * 5 + [True])
        monitor._loop(lambda: next(polls), lambda _: False)  # four answers, then UNAVAILABLE
        self.assertEqual(
            views,
            [RunView(True), RunView(True, RUNNING, "f"), RunView(True, SAVED, "f"), RunView()],
        )

    def test_a_wanted_report_takes_a_poll_that_starts_after_the_request(self) -> None:
        status = status_with_run(FAILED, "f", message="why")
        events: list[str] = []
        calls: list[int] = []  # events seen as each call starts

        class Stub:
            def GetStatus(self, request, timeout=None):  # noqa: N802
                calls.append(len(events))
                if len(calls) == 2:
                    monitor.report_run(lambda: events.append("then"))  # asked for while this answer is under way
                return status

        monitor = SensorStatusMonitor(Stub(), lambda state, address: None, on_run=lambda view: events.append("report"))
        polls = iter([False] * 4 + [True])
        monitor._loop(lambda: next(polls), lambda _: False)
        # The first answer is a change. The second may predate the request; the third is reported, once, then `then`.
        self.assertEqual(calls, [0, 1, 1, 3])
        self.assertEqual(events, ["report", "report", "then"])


if __name__ == "__main__":
    unittest.main()
