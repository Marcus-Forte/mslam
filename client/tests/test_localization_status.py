"""The localization part of the status as the viewer shows it, and its polling by the sensor monitor."""

import unittest

import grpc

from tests.helpers import make_outcome, make_status
from tests.test_localization_control import FakeRpcError, FakeStub

from localization_status import LocalizationView, alignment_html, mode_html, view_from_status  # noqa: E402
from proto_gen import slam_pb2  # noqa: E402
from sensor_status import SensorStatusMonitor  # noqa: E402

P = slam_pb2


class ViewTest(unittest.TestCase):
    def test_an_old_server_has_no_localization_part_and_shows_nothing(self) -> None:
        view = view_from_status(slam_pb2.SlamStatus(mode=P.SLAM_MODE_MAPPING))
        self.assertEqual(view, LocalizationView())
        self.assertFalse(view.present)
        self.assertEqual(mode_html(view), "")
        self.assertEqual(alignment_html(view), "")

    def test_a_mapping_server_shows_its_mode_only(self) -> None:
        view = view_from_status(make_status(P.LOCALIZATION_STATE_UNKNOWN, mode=P.SLAM_MODE_MAPPING))
        self.assertTrue(view.present)
        self.assertFalse(view.localization)
        self.assertIn("Mode: mapping", mode_html(view))
        self.assertNotIn("Tracking", mode_html(view))
        self.assertEqual(alignment_html(view), "")

    def test_each_localization_state_has_its_label(self) -> None:
        for state, label in (
            (P.LOCALIZATION_STATE_INITIALIZING, "Initializing"),
            (P.LOCALIZATION_STATE_TRACKING, "Tracking"),
            (P.LOCALIZATION_STATE_LOST, "Lost"),
            (P.LOCALIZATION_STATE_WAITING_FOR_POSE, "Waiting for pose"),
        ):
            html = mode_html(view_from_status(make_status(state)))
            self.assertIn("Mode: localization", html)
            self.assertIn(label, html)

    def test_lost_and_waiting_are_highlighted_and_the_others_are_not(self) -> None:
        bold = {
            state: "<b>" in mode_html(view_from_status(make_status(state)))
            for state in (
                P.LOCALIZATION_STATE_INITIALIZING,
                P.LOCALIZATION_STATE_TRACKING,
                P.LOCALIZATION_STATE_LOST,
                P.LOCALIZATION_STATE_WAITING_FOR_POSE,
            )
        }
        self.assertEqual(
            bold,
            {
                P.LOCALIZATION_STATE_INITIALIZING: False,
                P.LOCALIZATION_STATE_TRACKING: False,
                P.LOCALIZATION_STATE_LOST: True,
                P.LOCALIZATION_STATE_WAITING_FOR_POSE: True,
            },
        )

    def test_an_unknown_state_in_localization_shows_the_mode_only(self) -> None:
        html = mode_html(view_from_status(make_status(P.LOCALIZATION_STATE_UNKNOWN)))
        self.assertIn("Mode: localization", html)
        self.assertNotIn(",", html)

    def test_the_last_alignment_and_its_fit(self) -> None:
        status = make_status(
            P.LOCALIZATION_STATE_WAITING_FOR_POSE,
            alignment_reason=P.ALIGNMENT_REASON_LOW_MATCHED_FRACTION,
            matched=0.912,
            rms_m=0.0345,
        )
        html = alignment_html(view_from_status(status))
        self.assertIn("low matched fraction", html)
        self.assertIn("91.2 % matched", html)
        self.assertIn("RMS 34.5 mm", html)
        # No window aligned yet: nothing to show.
        self.assertEqual(alignment_html(view_from_status(make_status())), "")

    def test_the_view_changes_only_with_what_it_shows(self) -> None:
        a = view_from_status(make_status(P.LOCALIZATION_STATE_TRACKING, recent=[make_outcome(1, 1, 1)]))
        b = view_from_status(make_status(P.LOCALIZATION_STATE_TRACKING, recent=[make_outcome(2, 2, 3, "x")]))
        self.assertEqual(a, b)
        self.assertNotEqual(a, view_from_status(make_status(P.LOCALIZATION_STATE_LOST)))


class MonitorTest(unittest.TestCase):
    def monitor(self, stub: FakeStub, seen: list[LocalizationView]) -> SensorStatusMonitor:
        return SensorStatusMonitor(stub, lambda *_: None, on_localization=seen.append)

    def test_the_view_follows_the_polled_status_and_resets_when_the_server_goes(self) -> None:
        stub = FakeStub([make_status(P.LOCALIZATION_STATE_TRACKING)])
        monitor = self.monitor(stub, [])
        monitor.poll_once()
        self.assertEqual(monitor._latest_localization.state, P.LOCALIZATION_STATE_TRACKING)
        stub.status_error = FakeRpcError(grpc.StatusCode.UNAVAILABLE, "gone")
        monitor.poll_once()
        self.assertEqual(monitor._latest_localization, LocalizationView())

    def test_the_callback_runs_at_start_and_on_changes_only(self) -> None:
        stub = FakeStub([make_status(P.LOCALIZATION_STATE_INITIALIZING), make_status(P.LOCALIZATION_STATE_TRACKING)])
        seen: list[LocalizationView] = []
        monitor = self.monitor(stub, seen)
        waits = iter([False, False, False, True])
        monitor.start(lambda: False, lambda _s: next(waits))
        monitor._thread.join(timeout=5)
        self.assertEqual(
            [(v.present, v.state) for v in seen],
            [
                (False, P.LOCALIZATION_STATE_UNKNOWN),
                (True, P.LOCALIZATION_STATE_INITIALIZING),
                (True, P.LOCALIZATION_STATE_TRACKING),
            ],
        )


if __name__ == "__main__":
    unittest.main()
