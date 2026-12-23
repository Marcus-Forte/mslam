"""Trust row: the status view (and an absent trust), the units, the LED and sentence, and the status monitor's
callback."""

import math
import unittest

import grpc

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

from led import AMBER, GREEN, GREY  # noqa: E402
from proto_gen import slam_pb2  # noqa: E402
from sensor_status import SensorStatusMonitor  # noqa: E402
from trust_status import (  # noqa: E402
    HINT,
    TrustView,
    position_text,
    rotation_text,
    trust_html,
    view_from_status,
)


def status_with_trust(position: float, rotation: float, poorly: bool = False) -> slam_pb2.SlamStatus:
    status = slam_pb2.SlamStatus()
    status.trust.position_sigma_m = position
    status.trust.rotation_sigma_rad = rotation
    status.trust.poorly_constrained = poorly
    return status


class ViewTest(unittest.TestCase):
    def test_a_status_without_trust_has_no_row(self) -> None:
        view = view_from_status(slam_pb2.SlamStatus())
        self.assertEqual(view, TrustView())
        self.assertEqual(trust_html(view), "")

    def test_the_fields_are_read(self) -> None:
        view = view_from_status(status_with_trust(0.012, 0.0021, True))
        self.assertEqual(view, TrustView(True, 0.012, 0.0021, True))

    def test_a_trust_of_all_zeros_is_still_present(self) -> None:
        status = slam_pb2.SlamStatus()
        status.trust.SetInParent()
        self.assertTrue(view_from_status(status).present)


class UnitTest(unittest.TestCase):
    def test_position_is_in_mm_below_a_metre_then_in_m(self) -> None:
        for sigma, text in (
            (0.00004, "±0.04 mm"),
            (0.0007, "±0.7 mm"),
            (0.012, "±12 mm"),
            (0.25, "±250 mm"),
            (1.0, "±1.0 m"),
            (25.0, "±25 m"),
        ):
            self.assertEqual(position_text(sigma), text, sigma)

    def test_rotation_is_in_mrad_below_a_tenth_of_a_radian_then_in_degrees(self) -> None:
        for sigma, text in (
            (0.0003, "±0.3 mrad"),
            (0.0021, "±2.1 mrad"),
            (0.05, "±50 mrad"),
            (0.1, "±5.7°"),
            (0.5, "±29°"),
        ):
            self.assertEqual(rotation_text(sigma), text, sigma)

    def test_a_value_that_is_not_finite_is_unknown(self) -> None:
        for value in (math.inf, math.nan):
            self.assertEqual(position_text(value), "unknown")
            self.assertEqual(rotation_text(value), "unknown")


class RowTest(unittest.TestCase):
    def test_a_good_pose_is_green(self) -> None:
        text = trust_html(TrustView(True, 0.0007, 0.0003))
        self.assertIn(GREEN, text)
        self.assertIn(">Trust: position ±0.7 mm, rotation ±0.3 mrad<", text)
        self.assertIn(f'title="{HINT}"', text)

    def test_a_poorly_constrained_pose_is_amber_and_says_why(self) -> None:
        text = trust_html(TrustView(True, 0.012, 0.0021, True))
        self.assertIn(AMBER, text)
        self.assertIn(
            ">Trust: low, too little structure around the sensor (position ±12 mm, rotation ±2.1 mrad)<", text
        )

    def test_an_infinite_sigma_reads_unknown_and_is_not_green(self) -> None:
        text = trust_html(TrustView(True, math.inf, 0.0003))
        self.assertIn(GREY, text)
        self.assertNotIn(GREEN, text)
        self.assertIn("position unknown, rotation ±0.3 mrad", text)
        self.assertNotIn("inf", text)
        poorly = trust_html(TrustView(True, math.inf, math.inf, True))
        self.assertIn(AMBER, poorly)
        self.assertIn("(position unknown, rotation unknown)", poorly)


class Unavailable(grpc.RpcError):
    def code(self) -> grpc.StatusCode:
        return grpc.StatusCode.UNAVAILABLE


class MonitorTest(unittest.TestCase):
    def test_reports_the_trust_its_changes_and_its_disappearance(self) -> None:
        answers = [
            status_with_trust(math.inf, math.inf),
            status_with_trust(math.inf, math.inf),
            status_with_trust(0.001, 0.001),
            slam_pb2.SlamStatus(),
            status_with_trust(0.001, 0.001),
        ]

        class Stub:
            def GetStatus(self, request, timeout=None):  # noqa: N802
                if not answers:
                    raise Unavailable()
                return answers.pop(0)

        views: list[TrustView] = []
        monitor = SensorStatusMonitor(Stub(), lambda state, address: None, on_trust=views.append)
        polls = iter([False] * 6 + [True])
        monitor._loop(lambda: next(polls), lambda _: False)  # five answers, then UNAVAILABLE
        good = TrustView(True, 0.001, 0.001)
        self.assertEqual(views, [TrustView(True, math.inf, math.inf), good, TrustView(), good, TrustView()])


if __name__ == "__main__":
    unittest.main()
