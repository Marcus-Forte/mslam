"""Save row: the status view (and an absent save), the line, the reason of a failed request, and the status monitor's
callback, also the forced report after a request."""

import unittest

import grpc

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

from led import GREEN, GREY, RED  # noqa: E402
from proto_gen import slam_pb2  # noqa: E402
from save_status import SaveState, SaveView, failure_reason, save_html, view_from_status  # noqa: E402
from sensor_status import SensorStatusMonitor  # noqa: E402


def status_with_save(state: int, folder: str = "", error: str = "") -> slam_pb2.SlamStatus:
    status = slam_pb2.SlamStatus()
    status.save.state = state
    status.save.folder = folder
    status.save.error = error
    return status


class Failure(grpc.RpcError):
    def __init__(self, code: grpc.StatusCode, details: str = "") -> None:
        self._code, self._details = code, details

    def code(self) -> grpc.StatusCode:
        return self._code

    def details(self) -> str:
        return self._details


class ViewTest(unittest.TestCase):
    def test_a_status_without_save_is_absent(self) -> None:
        self.assertEqual(view_from_status(slam_pb2.SlamStatus()), SaveView())

    def test_a_save_part_of_all_zeros_is_still_present(self) -> None:
        status = slam_pb2.SlamStatus()
        status.save.SetInParent()
        self.assertEqual(view_from_status(status), SaveView(True))

    def test_every_state_is_read(self) -> None:
        for state, expected in (
            (slam_pb2.SAVE_STATE_NONE, SaveState.NONE),
            (slam_pb2.SAVE_STATE_SAVING, SaveState.SAVING),
            (slam_pb2.SAVE_STATE_SAVED, SaveState.SAVED),
            (slam_pb2.SAVE_STATE_FAILED, SaveState.FAILED),
        ):
            view = view_from_status(status_with_save(state, "f", "e"))
            self.assertEqual(view, SaveView(True, expected, "f", "e"), state)


class LineTest(unittest.TestCase):
    def test_nothing_before_the_first_save(self) -> None:
        self.assertEqual(save_html(SaveView()), "")
        self.assertEqual(save_html(SaveView(True)), "")

    def test_each_state_has_its_line_and_colour(self) -> None:
        for view, text, colour in (
            (SaveView(True, SaveState.SAVING, "f"), ">Saving f<", GREY),
            (SaveView(True, SaveState.SAVED, "f"), ">Saved f<", GREEN),
            (SaveView(True, SaveState.FAILED, "f", "no scan has a pose yet"), ">Save failed: no scan has", RED),
        ):
            line = save_html(view)
            self.assertIn(text, line)
            self.assertIn(f"color:{colour}", line)

    def test_server_text_is_escaped(self) -> None:
        for view in (
            SaveView(True, SaveState.SAVING, "<b>"),
            SaveView(True, SaveState.SAVED, "<b>"),
            SaveView(True, SaveState.FAILED, error="<b>"),
        ):
            self.assertIn("&lt;b&gt;", save_html(view))
            self.assertNotIn("<b>", save_html(view))


class FailureReasonTest(unittest.TestCase):
    def test_a_refusal_is_in_the_servers_words(self) -> None:
        exc = Failure(grpc.StatusCode.FAILED_PRECONDITION, "another save is under way: f")
        self.assertEqual(failure_reason(exc), "another save is under way: f")

    def test_no_answer_is_said_plainly(self) -> None:
        for code in (grpc.StatusCode.UNAVAILABLE, grpc.StatusCode.DEADLINE_EXCEEDED):
            self.assertEqual(failure_reason(Failure(code, "long text")), "no answer from the SLAM server")

    def test_an_error_without_details_gives_its_code(self) -> None:
        self.assertEqual(failure_reason(Failure(grpc.StatusCode.UNKNOWN)), "UNKNOWN")


class MonitorTest(unittest.TestCase):
    def test_reports_the_save_its_changes_and_its_disappearance(self) -> None:
        saving = status_with_save(slam_pb2.SAVE_STATE_SAVING, "f")
        saved = status_with_save(slam_pb2.SAVE_STATE_SAVED, "f")
        answers = [status_with_save(slam_pb2.SAVE_STATE_NONE), saving, saving, saved]

        class Stub:
            def GetStatus(self, request, timeout=None):  # noqa: N802
                if not answers:
                    raise Failure(grpc.StatusCode.UNAVAILABLE)
                return answers.pop(0)

        views: list[SaveView] = []
        monitor = SensorStatusMonitor(Stub(), lambda state, address: None, on_save=views.append)
        polls = iter([False] * 5 + [True])
        monitor._loop(lambda: next(polls), lambda _: False)  # four answers, then UNAVAILABLE
        self.assertEqual(
            views,
            [SaveView(True), SaveView(True, SaveState.SAVING, "f"), SaveView(True, SaveState.SAVED, "f"), SaveView()],
        )

    def test_a_wanted_report_takes_a_poll_that_starts_after_the_request(self) -> None:
        status = status_with_save(slam_pb2.SAVE_STATE_FAILED, "f", "why")
        views: list[SaveView] = []
        calls: list[int] = []  # reports seen as each call starts

        class Stub:
            def GetStatus(self, request, timeout=None):  # noqa: N802
                calls.append(len(views))
                if len(calls) == 2:
                    monitor.report_save()  # asked for while this answer is under way
                return status

        monitor = SensorStatusMonitor(Stub(), lambda state, address: None, on_save=views.append)
        polls = iter([False] * 4 + [True])
        monitor._loop(lambda: next(polls), lambda _: False)
        # The first answer is a change. The second may predate the request; the third is reported, once.
        self.assertEqual(calls, [0, 1, 1, 2])
        self.assertEqual(len(views), 2)
        self.assertEqual(views[0], views[1])


if __name__ == "__main__":
    unittest.main()
