"""The run buttons: the RPC each sends, and what a reset does only once the server accepted it. The camera resets:
which callback each button calls. The save button: the reply shown at once, the refusal kept, and what the status
monitor shows afterwards."""

import unittest
from unittest import mock

import grpc

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

from control_panel import (  # noqa: E402
    RESET_CAMERA_LABEL,
    SAVE_RPC_TIMEOUT_SEC,
    RunButtons,
    SaveButton,
    add_reset_camera_buttons,
)
from led import GREEN, GREY, RED  # noqa: E402
from proto_gen import slam_pb2  # noqa: E402
from save_status import SaveState, SaveView  # noqa: E402
from sensor_status import SensorStatusMonitor  # noqa: E402
from tests.test_save_status import Failure, status_with_save  # noqa: E402


class RunButtonsTest(unittest.TestCase):
    def setUp(self) -> None:
        self.gui = mock.Mock()
        self.handlers: dict = {}

        def add_button(label: str):
            return mock.Mock(on_click=lambda handler: self.handlers.__setitem__(label, handler))

        self.gui.add_button = add_button
        self.stub = mock.Mock()
        self.resets: list[None] = []
        RunButtons(self.gui, self.stub, lambda: self.resets.append(None))

    def test_each_button_sends_its_rpc(self) -> None:
        for label in ("Start", "Stop", "Reset"):
            with self.assertLogs("control_panel", level="INFO") as logs:
                self.handlers[label](None)
            getattr(self.stub, label).assert_called_once()
            self.assertIn(f"Sent {label} command", logs.output[0])
        self.assertEqual(len(self.resets), 1)

    def test_a_failed_reset_clears_nothing(self) -> None:
        self.stub.Reset.side_effect = grpc.RpcError()
        with self.assertLogs("control_panel", level="ERROR") as logs:
            self.handlers["Reset"](None)
        self.assertIn("Reset RPC failed", logs.output[0])
        self.assertEqual(self.resets, [])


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


class FakeSlam:
    """`SaveRun` answers `folder`, or raises `refusal`; `GetStatus` answers `status`."""

    def __init__(self) -> None:
        self.status = status_with_save(slam_pb2.SAVE_STATE_NONE)
        self.folder = "2026-12-26_10-00-00"
        self.refusal: grpc.RpcError | None = None
        self.requests: list[float] = []

    def SaveRun(self, request, timeout=None):  # noqa: N802
        self.requests.append(timeout)
        if self.refusal is not None:
            raise self.refusal
        return slam_pb2.SaveRunReply(folder=self.folder)

    def GetStatus(self, request, timeout=None):  # noqa: N802
        return self.status


class SaveButtonTest(unittest.TestCase):
    def setUp(self) -> None:
        self.gui = mock.Mock()
        self.button = mock.Mock(visible=False, disabled=False)
        self.button.on_click = lambda handler: setattr(self, "click", lambda: handler(None))
        self.line = mock.Mock(content="", visible=False)
        self.gui.add_button.return_value = self.button
        self.gui.add_html.return_value = self.line
        self.slam = FakeSlam()
        self.save = SaveButton(self.gui, self.slam, lambda: self.monitor.report_save())
        self.monitor = SensorStatusMonitor(self.slam, lambda state, address: None, on_save=self.save.show_status)

    def poll(self) -> None:
        polls = iter([False, True])
        self.monitor._loop(lambda: next(polls), lambda _: False)

    def assert_line(self, text: str, colour: str) -> None:
        self.assertIn(f">{text}<", self.line.content)
        self.assertIn(f"color:{colour}", self.line.content)

    def test_hidden_without_a_save_part(self) -> None:
        self.assertFalse(self.gui.add_button.call_args.kwargs["visible"])
        self.assertFalse(self.gui.add_html.call_args.kwargs["visible"])
        self.poll()
        self.assertTrue(self.button.visible)
        self.assertTrue(self.line.visible)
        self.assertEqual(self.line.content, "")
        self.slam.status = slam_pb2.SlamStatus()
        self.poll()
        self.assertFalse(self.button.visible)
        self.assertFalse(self.line.visible)

    def test_an_accepted_click_shows_the_folder_as_saving_at_once(self) -> None:
        self.poll()
        with self.assertLogs("control_panel", level="INFO"):
            self.click()
        self.assertEqual(self.slam.requests, [SAVE_RPC_TIMEOUT_SEC])
        self.assertTrue(self.button.disabled)
        self.assert_line(f"Saving {self.slam.folder}", GREY)
        self.slam.status = status_with_save(slam_pb2.SAVE_STATE_SAVED, self.slam.folder)
        self.poll()
        self.assertFalse(self.button.disabled)
        self.assert_line(f"Saved {self.slam.folder}", GREEN)

    def test_another_clients_save_shows_through_the_status(self) -> None:
        self.save.show_status(SaveView(True, SaveState.SAVING, "theirs"))
        self.assertTrue(self.button.disabled)
        self.assert_line("Saving theirs", GREY)
        self.assertEqual(self.slam.requests, [])

    def test_a_save_that_fails_like_the_last_one_still_ends(self) -> None:
        # No poll sees it saving, and the status afterwards equals the one reported before the click.
        self.slam.status = status_with_save(slam_pb2.SAVE_STATE_FAILED, self.slam.folder, "no scan has a pose yet")
        self.poll()
        with self.assertLogs("control_panel", level="INFO"):
            self.click()
        self.assertTrue(self.button.disabled)
        self.poll()
        self.assertFalse(self.button.disabled)
        self.assert_line("Save failed: no scan has a pose yet", RED)

    def test_a_refusal_stays_until_the_status_changes(self) -> None:
        self.slam.status = status_with_save(slam_pb2.SAVE_STATE_SAVED, "old")
        self.poll()
        self.slam.refusal = Failure(grpc.StatusCode.FAILED_PRECONDITION, "cannot create <folder>")
        with self.assertLogs("control_panel", level="ERROR"):
            self.click()
        for _ in range(3):
            self.assert_line("Save failed: cannot create &lt;folder&gt;", RED)
            self.assertFalse(self.button.disabled)
            self.poll()
        self.slam.status = status_with_save(slam_pb2.SAVE_STATE_SAVING, "theirs")
        self.poll()
        self.assert_line("Saving theirs", GREY)

    def test_a_refusal_does_not_enable_a_button_the_status_disabled(self) -> None:
        self.save.show_status(SaveView(True, SaveState.SAVING, "theirs"))
        self.slam.refusal = Failure(grpc.StatusCode.FAILED_PRECONDITION, "another save is under way: theirs")
        with self.assertLogs("control_panel", level="ERROR"):
            self.click()
        self.assertTrue(self.button.disabled)

    def test_an_unanswered_request_is_an_error_line(self) -> None:
        self.poll()
        for code in (grpc.StatusCode.UNAVAILABLE, grpc.StatusCode.DEADLINE_EXCEEDED):
            self.slam.refusal = Failure(code, "failed to connect")
            with self.assertLogs("control_panel", level="ERROR"):
                self.click()
            self.assert_line("Save failed: no answer from the SLAM server", RED)
            self.assertFalse(self.button.disabled)


if __name__ == "__main__":
    unittest.main()
