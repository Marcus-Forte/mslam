"""The run controls: what each state of the run allows, the request each button sends, the buttons off until a
status from after the request, and a refusal's line. The camera resets: which callback each button calls."""

import unittest
from unittest import mock

import grpc

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

from control_panel import (  # noqa: E402
    PREFIX_LABEL,
    RAW_DATA_LABEL,
    RESET_CAMERA_LABEL,
    RUN_RPC_TIMEOUT_SEC,
    RunControls,
    add_reset_camera_buttons,
)
from led import AMBER, GREEN, RED  # noqa: E402
from proto_gen import slam_pb2  # noqa: E402
from run_status import view_from_status as view_of  # noqa: E402
from sensor_status import SensorStatusMonitor  # noqa: E402
from tests.test_run_status import FAILED, RUNNING, SAVED, SAVING, STOPPED, Failure, status_with_run  # noqa: E402


class FakeSlam:
    """`Start` and `Stop` keep their request and raise `refusal`, if set; `GetStatus` answers `status`, or raises it
    if it is an error."""

    def __init__(self) -> None:
        self.status: slam_pb2.SlamStatus | grpc.RpcError = status_with_run(STOPPED)
        self.refusal: grpc.RpcError | None = None
        self.requests: list[tuple[str, object, float]] = []
        self.during_request = lambda: None

    def Start(self, request, timeout=None):  # noqa: N802
        return self._request("Start", request, timeout)

    def Stop(self, request, timeout=None):  # noqa: N802
        return self._request("Stop", request, timeout)

    def GetStatus(self, request, timeout=None):  # noqa: N802
        if isinstance(self.status, grpc.RpcError):
            raise self.status
        return self.status

    def _request(self, name: str, request: object, timeout: float):
        self.requests.append((name, request, timeout))
        self.during_request()
        if self.refusal is not None:
            raise self.refusal
        return slam_pb2.Empty()


class RunControlsTest(unittest.TestCase):
    def setUp(self) -> None:
        self.handlers: dict = {}
        self.buttons: dict = {}
        gui = mock.Mock()

        def add_button(label: str, disabled: bool):
            button = mock.Mock(disabled=disabled)
            button.on_click = lambda handler: self.handlers.__setitem__(label, handler)
            self.buttons[label] = button
            return button

        def add_checkbox(label: str, initial_value: bool, disabled: bool, hint: str):
            self.assertEqual(label, RAW_DATA_LABEL)
            self.box = mock.Mock(value=initial_value, disabled=disabled)
            return self.box

        def add_text(label: str, initial_value: str, disabled: bool, hint: str):
            self.assertEqual(label, PREFIX_LABEL)
            self.prefix = mock.Mock(value=initial_value, disabled=disabled)
            return self.prefix

        gui.add_button = add_button
        gui.add_text = add_text
        gui.add_checkbox = add_checkbox
        self.line = gui.add_html.return_value
        self.line.content = ""
        self.slam = FakeSlam()
        self.controls = RunControls(gui, self.slam, lambda done: self.monitor.report_run(done))
        self.monitor = SensorStatusMonitor(self.slam, lambda state, address: None, on_run=self.controls.show_status)

    def poll(self) -> None:
        polls = iter([False, True])
        self.monitor._loop(lambda: next(polls), lambda _: False)

    def click(self, label: str) -> None:
        self.handlers[label](None)

    def enabled(self) -> tuple[bool, bool, bool]:
        """Start, Stop, checkbox; the prefix field goes with the checkbox."""
        self.assertEqual(self.prefix.disabled, self.box.disabled)
        return (not self.buttons["Start"].disabled, not self.buttons["Stop"].disabled, not self.box.disabled)

    def assert_line(self, text: str, colour: str) -> None:
        self.assertIn(f">{text}<", self.line.content)
        self.assertIn(colour, self.line.content)

    def test_nothing_is_on_before_the_first_status_and_the_box_is_unticked(self) -> None:
        self.assertEqual(self.enabled(), (False, False, False))
        self.assertFalse(self.box.value)
        self.assertEqual(self.line.content, "")

    def test_each_state_allows_its_controls(self) -> None:
        for state in (STOPPED, SAVED, FAILED):
            self.slam.status = status_with_run(state, "f", raw_data=True)
            self.poll()
            self.assertEqual(self.enabled(), (True, False, True), state)
            self.assertFalse(self.box.value, state)  # the user's choice, not the last run's
        for state, expected in ((RUNNING, (False, True, False)), (SAVING, (False, False, False))):
            for raw_data in (True, False):
                self.slam.status = status_with_run(state, "f", raw_data)
                self.poll()
                self.assertEqual(self.enabled(), expected, state)
                self.assertEqual(self.box.value, raw_data, state)

    def test_without_a_run_part_or_an_answer_nothing_is_on(self) -> None:
        for absent in (slam_pb2.SlamStatus(), Failure(grpc.StatusCode.UNAVAILABLE)):
            self.slam.status = status_with_run(STOPPED)
            self.poll()
            self.slam.status = absent
            self.poll()
            self.assertEqual(self.enabled(), (False, False, False))
            self.assertEqual(self.line.content, "")

    def test_start_sends_the_prefix_with_blanks_as_hyphens(self) -> None:
        self.assertEqual(self.prefix.value, "scan")
        for typed, sent in (
            (None, "scan"),  # the untouched field
            ("kitchen", "kitchen"),
            ("  living  room\t2 ", "living-room-2"),
            ("", ""),  # the server's default
            ("   ", ""),
        ):
            self.slam.status = status_with_run(STOPPED)
            self.poll()
            if typed is not None:
                self.prefix.value = typed
            with self.assertLogs("control_panel", level="INFO"):
                self.click("Start")
            self.assertEqual(self.slam.requests[-1][1], slam_pb2.StartRequest(prefix=sent), typed)
            self.poll()

    def test_the_prefix_is_locked_during_a_run_and_keeps_its_text(self) -> None:
        self.poll()
        self.prefix.value = "kitchen"
        for state in (RUNNING, SAVING, SAVED):
            self.slam.status = status_with_run(state, "f")
            self.poll()
            self.assertEqual(self.prefix.disabled, state != SAVED, state)
            self.assertEqual(self.prefix.value, "kitchen", state)

    def test_start_sends_the_state_of_the_box(self) -> None:
        for ticked in (False, True):
            self.slam.status = status_with_run(STOPPED)
            self.poll()
            self.box.value = ticked
            with self.assertLogs("control_panel", level="INFO") as logs:
                self.click("Start")
            self.assertIn("Sent Start command", logs.output[0])
            self.assertEqual(
                self.slam.requests[-1],
                ("Start", slam_pb2.StartRequest(raw_data=ticked, prefix="scan"), RUN_RPC_TIMEOUT_SEC),
            )
            self.poll()

    def test_stop_sends_stop(self) -> None:
        self.slam.status = status_with_run(RUNNING, "f")
        self.poll()
        with self.assertLogs("control_panel", level="INFO"):
            self.click("Stop")
        self.assertEqual(self.slam.requests, [("Stop", slam_pb2.Empty(), RUN_RPC_TIMEOUT_SEC)])

    def test_both_buttons_are_off_from_the_click_until_a_status_from_after_it(self) -> None:
        self.poll()
        seen: list[tuple[bool, bool, bool]] = []
        self.slam.during_request = lambda: seen.append(self.enabled())
        with self.assertLogs("control_panel", level="INFO"):
            self.click("Start")
        self.assertEqual(seen, [(False, False, False)])
        # A change that a poll from before the request brings.
        self.controls.show_status(view_of(status_with_run(RUNNING, "f")))
        self.assertEqual(self.enabled(), (False, False, False))
        self.assert_line("Running: f", GREEN)
        self.slam.status = status_with_run(RUNNING, "f")
        self.poll()
        self.assertEqual(self.enabled(), (False, True, False))

    def test_the_buttons_come_back_when_the_status_did_not_change(self) -> None:
        self.slam.status = status_with_run(FAILED, message="no scan has a pose yet")
        self.poll()
        with self.assertLogs("control_panel", level="INFO"):
            self.click("Start")
        self.assertEqual(self.enabled(), (False, False, False))
        self.poll()  # the run has already ended like the one before
        self.assertEqual(self.enabled(), (True, False, True))
        self.assert_line("Not saved: no scan has a pose yet", RED)

    def test_a_second_click_does_nothing(self) -> None:
        self.poll()
        with self.assertLogs("control_panel", level="INFO"):
            self.click("Start")
        self.click("Start")
        self.click("Stop")
        self.assertEqual([name for name, _, _ in self.slam.requests], ["Start"])

    def test_a_refusal_stays_until_the_status_changes(self) -> None:
        self.slam.status = status_with_run(SAVED, "old")
        self.poll()
        self.slam.refusal = Failure(grpc.StatusCode.FAILED_PRECONDITION, "cannot create <folder>")
        with self.assertLogs("control_panel", level="ERROR"):
            self.click("Start")
        for _ in range(3):
            self.assert_line("Start failed: cannot create &lt;folder&gt;", RED)
            self.assertEqual(self.enabled(), (True, False, True))
            self.poll()
        self.slam.status = status_with_run(RUNNING, message="runs_folder is not set")
        self.poll()
        self.assert_line("Running, will not be saved: runs_folder is not set", AMBER)

    def test_an_unanswered_request_is_an_error_line(self) -> None:
        self.slam.status = status_with_run(RUNNING, "f")
        self.poll()
        for code in (grpc.StatusCode.UNAVAILABLE, grpc.StatusCode.DEADLINE_EXCEEDED):
            self.slam.refusal = Failure(code, "failed to connect")
            with self.assertLogs("control_panel", level="ERROR"):
                self.click("Stop")
            self.assert_line("Stop failed: no answer from the SLAM server", RED)
            self.assertEqual(self.enabled(), (False, True, False))

    def test_a_run_another_client_started_shows_through_the_status(self) -> None:
        self.poll()
        self.slam.status = status_with_run(RUNNING, "theirs", raw_data=True)
        self.poll()
        self.assertEqual(self.enabled(), (False, True, False))
        self.assertTrue(self.box.value)
        self.assert_line("Running: theirs", GREEN)
        self.assertEqual(self.slam.requests, [])

    def test_a_viewer_that_starts_during_a_run_with_raw_data_shows_it(self) -> None:
        self.slam.status = status_with_run(RUNNING, "f", raw_data=True)
        self.poll()
        self.assertEqual(self.enabled(), (False, True, False))
        self.assertTrue(self.box.value)
        self.assert_line("Running: f", GREEN)


class ResetCameraButtonsTest(unittest.TestCase):
    def test_each_button_calls_its_reset(self) -> None:
        handlers: dict = {}
        gui = mock.Mock()
        gui.add_button = lambda label, hint: mock.Mock(on_click=lambda handler: handlers.__setitem__(label, handler))
        calls: list[str] = []
        add_reset_camera_buttons(gui, lambda: calls.append("origin"), lambda: calls.append("sensor"))
        self.assertEqual(list(handlers), [RESET_CAMERA_LABEL, "Reset camera to sensor"])
        for handler in handlers.values():
            handler(None)
        self.assertEqual(calls, ["origin", "sensor"])


if __name__ == "__main__":
    unittest.main()
