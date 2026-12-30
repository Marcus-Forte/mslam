"""The panel's request rows: pending, progress, outcome, and only the newest request's lines."""

import unittest
from types import SimpleNamespace
from unittest import mock

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

import localization_panel  # noqa: E402
from localization_control import Outcome, PoseHint, Progress, Result  # noqa: E402
from localization_panel import LocalizationPanel  # noqa: E402
from localization_status import LocalizationView  # noqa: E402


class RecordingRow:
    def __init__(self) -> None:
        self.lines: list[str] = []

    @property
    def content(self) -> str:
        return self.lines[-1]

    @content.setter
    def content(self, value: str) -> None:
        self.lines.append(value)


class RequestRowTest(unittest.TestCase):
    def setUp(self) -> None:
        self.panel = LocalizationPanel(mock.MagicMock(), None, "/slam", None, None, 0.01)
        self.panel._mode_outcome = self.mode_row = RecordingRow()
        self.panel._pose_outcome = self.pose_row = RecordingRow()
        self.panel._place_checkbox = self.place = SimpleNamespace(value=True)

    def run_with(self, result: Result, sent: int | Outcome = 3):
        def await_outcome(stub, kind, request_id, timeout, on_progress=None):
            if on_progress is not None:
                on_progress(Progress("initializing", applied=True))
            return Outcome(result, request_id)

        return mock.patch.multiple(
            localization_panel,
            await_outcome=await_outcome,
            send_set_mode=lambda stub, mode: sent,
            send_set_pose=lambda stub, hint: sent,
        )

    def test_a_mode_switch_shows_no_progress(self) -> None:
        with self.run_with(Result.APPLIED):
            self.panel._run_set_mode(0, "SetMode mapping", "mapping")
        texts = [line.split(">")[1].split("<")[0] for line in self.mode_row.lines]
        self.assertEqual(
            texts,
            ["SetMode mapping: sending", "SetMode mapping: request 3 pending", "SetMode mapping: request 3 applied"],
        )

    def test_an_accepted_pose_shows_its_progress_and_unticks_place(self) -> None:
        with self.run_with(Result.ACCEPTED):
            self.panel._run_set_pose(0, "SetPose", PoseHint(0.0, 0.0, 0.0))
        self.assertEqual(len(self.pose_row.lines), 4)
        self.assertIn("state initializing", self.pose_row.lines[2])
        self.assertIn("request 3 accepted", self.pose_row.lines[3])
        self.assertFalse(self.place.value)

    def test_a_rejected_pose_and_a_failed_send_keep_place(self) -> None:
        with self.run_with(Result.REJECTED):
            self.panel._run_set_pose(0, "SetPose", PoseHint(0.0, 0.0, 0.0))
        with self.run_with(Result.ACCEPTED, Outcome(Result.ERROR, reason="SetPose failed: down")):
            self.panel._run_set_pose(0, "SetPose", PoseHint(0.0, 0.0, 0.0))
        self.assertIn("SetPose failed: down", self.pose_row.content)
        self.assertTrue(self.place.value)

    def test_an_older_request_writes_nothing(self) -> None:
        with self.run_with(Result.ACCEPTED):
            self.panel._run_set_pose(-1, "SetPose", PoseHint(0.0, 0.0, 0.0))
        self.assertEqual(self.pose_row.lines, [])
        self.assertTrue(self.place.value)

    def test_the_end_of_a_run_empties_the_rows_for_good(self) -> None:
        def await_outcome(stub, kind, request_id, timeout, on_progress=None):
            self.panel.show_status(LocalizationView())  # the run ends while the request is followed
            return Outcome(Result.ACCEPTED, request_id)

        with self.run_with(Result.APPLIED):
            self.panel._run_set_mode(0, "SetMode mapping", "mapping")
        with self.run_with(Result.ACCEPTED), mock.patch.object(localization_panel, "await_outcome", await_outcome):
            self.panel._run_set_pose(0, "SetPose", PoseHint(0.0, 0.0, 0.0))
        self.assertEqual(self.mode_row.content, "")
        self.assertEqual(self.pose_row.content, "")


if __name__ == "__main__":
    unittest.main()
