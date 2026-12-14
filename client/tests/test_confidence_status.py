"""Confidence: the status view (and an absent confidence), the LED, the pose split, the HTML rows, the plot history,
the ellipsoid's geometry, and the status monitor's callback against a real in-process gRPC server."""

import math
import threading
import unittest
from concurrent import futures

import grpc
import numpy as np

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

from confidence_status import (  # noqa: E402
    ROTATION_LOCALIZABILITY_GATE,
    TRANSLATION_LOCALIZABILITY_GATE,
    ConfidenceHistory,
    ConfidenceView,
    Led,
    ScanView,
    WindowView,
    bar_html,
    ellipsoid_for,
    led_state,
    localizability_html,
    numbers_html,
    pose_split,
    position_ellipsoid,
    view_from_status,
    window_html,
)
from placement import wxyz_to_matrix  # noqa: E402
from proto_gen import slam_pb2, slam_pb2_grpc  # noqa: E402
from sensor_status import SensorStatusMonitor  # noqa: E402


def rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def full_status() -> slam_pb2.SlamStatus:
    status = slam_pb2.SlamStatus()
    c = status.confidence
    c.scan = 42
    c.stamp_ns = 1_700_000_000_000_000_123
    c.valid = True
    c.sigma_position_m = 0.0012
    c.sigma_position_axis.extend([1.0, 0.0, 0.0])
    c.sigma_rotation_rad = 4e-4
    c.sigma_rotation_axis.extend([0.0, 0.0, 1.0])
    c.lidar_share = 5.4
    c.imu_share = 18.6
    c.lidar_consistency = 1.01
    c.sigma0_m = 0.011
    c.translation_information.extend([0.05, 0.1, 0.3])
    c.translation_directions.extend([1, 0, 0, 0, 1, 0, 0, 0, 1])
    c.rotation_information.extend([0.4, 0.8, 1.2])
    c.rotation_directions.extend([0, 0, 1, 1, 0, 0, 0, 1, 0])
    c.sensor_covariance.extend(float(10 * r + k) for r in range(6) for k in range(6))
    c.pose_covariance.extend([0.0] * 36)
    w = status.confidence_window
    w.first_scan, w.last_scan, w.scans, w.valid = 21, 40, 20, 20
    w.sigma_position_max_m = 0.0025
    w.sigma_rotation_max_rad = 9e-4
    w.lidar_share_min = 4.6
    w.translation_localizability_min = 0.05
    w.translation_localizability_min_scan = 33
    w.rotation_localizability_min = 0.3
    w.rotation_localizability_min_scan = 35
    w.low_lidar_share_scans = 2
    return status


class ViewTest(unittest.TestCase):
    def test_a_status_without_a_confidence_shows_nothing(self) -> None:
        view = view_from_status(slam_pb2.SlamStatus())
        self.assertEqual(view, ConfidenceView())
        self.assertFalse(view.present)
        self.assertIs(led_state(view)[0], Led.GREY)
        self.assertEqual(bar_html(view), "")
        self.assertEqual(localizability_html(view), "")

    def test_the_fields_are_read(self) -> None:
        view = view_from_status(full_status())
        self.assertTrue(view.present)
        scan = view.scan
        self.assertEqual(scan.scan, 42)
        self.assertEqual(scan.stamp_ns, 1_700_000_000_000_000_123)
        self.assertTrue(scan.valid)
        self.assertEqual(scan.sigma_position_axis, (1.0, 0.0, 0.0))
        self.assertAlmostEqual(scan.lidar_share, 5.4)
        self.assertEqual(scan.translation_information, (0.05, 0.1, 0.3))
        self.assertEqual(scan.rotation_directions[0], (0.0, 0.0, 1.0))
        matrix = scan.sensor_covariance_matrix()
        self.assertEqual(matrix.shape, (6, 6))
        self.assertEqual(matrix[1, 2], 12.0)  # row-major on the wire
        self.assertEqual(view.window.first_scan, 21)
        self.assertEqual(view.window.low_lidar_share_scans, 2)

    def test_a_status_with_a_scan_but_no_window_yet(self) -> None:
        status = full_status()
        status.ClearField("confidence_window")
        view = view_from_status(status)
        self.assertTrue(view.present)
        self.assertIsNone(view.window)
        self.assertIs(led_state(view)[0], Led.GREEN)
        self.assertIn("none yet", window_html(view))

    def test_an_invalid_scan_has_no_covariance(self) -> None:
        status = slam_pb2.SlamStatus()
        status.confidence.scan = 7
        view = view_from_status(status)
        self.assertTrue(view.present)
        self.assertIsNone(view.scan.sensor_covariance_matrix())
        self.assertIn("no constraints", numbers_html(view))


class LedTest(unittest.TestCase):
    def setUp(self) -> None:
        self.scan = ScanView(scan=5, valid=True, lidar_share=5.5)
        self.window = WindowView(
            first_scan=1,
            last_scan=20,
            translation_localizability_min=0.1,
            rotation_localizability_min=0.5,
        )

    def test_green_when_well_constrained(self) -> None:
        led, reason = led_state(ConfidenceView(self.scan, self.window))
        self.assertIs(led, Led.GREEN)
        self.assertIn("1-20", reason)

    def test_red_for_an_invalid_or_degenerate_scan(self) -> None:
        invalid = ScanView(scan=5, valid=False)
        self.assertIs(led_state(ConfidenceView(invalid, self.window))[0], Led.RED)
        degenerate = ScanView(scan=5, valid=True, degenerate=True)
        led, reason = led_state(ConfidenceView(degenerate, self.window))
        self.assertIs(led, Led.RED)
        self.assertIn("degenerate", reason)

    def test_amber_below_either_gate(self) -> None:
        weak_t = WindowView(
            translation_localizability_min=TRANSLATION_LOCALIZABILITY_GATE * 0.5,
            translation_localizability_min_scan=12,
            rotation_localizability_min=0.5,
        )
        led, reason = led_state(ConfidenceView(self.scan, weak_t))
        self.assertIs(led, Led.AMBER)
        self.assertIn("translation", reason)
        self.assertIn("scan 12", reason)
        weak_r = WindowView(
            translation_localizability_min=0.1, rotation_localizability_min=ROTATION_LOCALIZABILITY_GATE / 2
        )
        led, reason = led_state(ConfidenceView(self.scan, weak_r))
        self.assertIs(led, Led.AMBER)
        self.assertIn("rotation", reason)
        # At the gate is not below it.
        at = WindowView(
            translation_localizability_min=TRANSLATION_LOCALIZABILITY_GATE,
            rotation_localizability_min=ROTATION_LOCALIZABILITY_GATE,
        )
        self.assertIs(led_state(ConfidenceView(self.scan, at))[0], Led.GREEN)


class SplitAndHtmlTest(unittest.TestCase):
    def test_pose_split(self) -> None:
        lidar, imu = pose_split(5.4)
        self.assertAlmostEqual(lidar, 0.9)
        self.assertAlmostEqual(imu, 0.1)
        self.assertEqual(pose_split(6.0), (1.0, 0.0))  # LiDAR-only scan
        self.assertEqual(pose_split(6.0000001), (1.0, 0.0))
        self.assertEqual(pose_split(-1e-9), (0.0, 1.0))

    def test_rows_show_the_numbers(self) -> None:
        view = view_from_status(full_status())
        numbers = numbers_html(view)
        self.assertIn("1.20 mm", numbers)
        self.assertIn("0.400 mrad", numbers)
        self.assertIn("11.0 mm", numbers)
        self.assertIn("not calibrated", numbers)
        self.assertIn("LiDAR 90 %", bar_html(view))
        self.assertIn("IMU 10 %", bar_html(view))
        self.assertIn("0.050", localizability_html(view))
        window = window_html(view)
        self.assertIn("21-40", window)
        self.assertIn("2.50 mm", window)
        self.assertIn("2 below 5", window)

    def test_an_infinite_sigma_is_shown_as_infinity(self) -> None:
        view = ConfidenceView(ScanView(valid=True, degenerate=True, sigma_position_m=math.inf), None)
        self.assertIn("∞ mm", numbers_html(view))


class HistoryTest(unittest.TestCase):
    def test_keeps_the_last_seconds_of_windows(self) -> None:
        history = ConfidenceHistory(seconds=10.0)
        window = WindowView(sigma_position_max_m=0.002, lidar_share_min=5.5)
        history.add(0.0, ConfidenceView(ScanView(valid=True), None))  # no window: nothing
        for t in range(0, 15):
            history.add(float(t), ConfidenceView(ScanView(valid=True), window))
        seconds, sigma, share = history.arrays(14.0)
        self.assertEqual(len(seconds), 11)  # t = 4 .. 14
        self.assertEqual(seconds[0], -10.0)
        self.assertEqual(seconds[-1], 0.0)
        self.assertAlmostEqual(sigma[0], 2.0)
        self.assertEqual(share[0], 5.5)
        history.clear()
        self.assertEqual(len(history.arrays(14.0)[0]), 0)


class EllipsoidTest(unittest.TestCase):
    def test_radii_and_rotation_reproduce_the_position_block(self) -> None:
        R = rotation(np.array([1.0, 2.0, 0.5]), 0.7)
        sigmas = np.array([1e-3, 2e-3, 3e-3])
        block = R @ np.diag(sigmas**2) @ R.T
        covariance = np.zeros((6, 6))
        covariance[:3, :3] = block
        covariance[3:, 3:] = np.eye(3) * 1e-8
        ellipsoid = position_ellipsoid(covariance, exaggeration=100.0)
        np.testing.assert_allclose(np.sort(ellipsoid.radii), 3.0 * 100.0 * sigmas, rtol=1e-9)
        # The unit sphere scaled by the radii and rotated is the 3-sigma, x100 ellipsoid of the block.
        rotation_matrix = wxyz_to_matrix(ellipsoid.wxyz)
        self.assertAlmostEqual(np.linalg.det(rotation_matrix), 1.0, places=9)
        rebuilt = rotation_matrix @ np.diag(ellipsoid.radii**2) @ rotation_matrix.T
        np.testing.assert_allclose(rebuilt, (300.0**2) * block, rtol=1e-9, atol=1e-15)

    def test_a_degenerate_block_has_no_ellipsoid_and_a_flat_one_has_a_floor(self) -> None:
        covariance = np.zeros((6, 6))
        covariance[0, 0] = math.inf
        self.assertIsNone(position_ellipsoid(covariance))
        flat = np.zeros((6, 6))
        flat[2, 2] = 1e-6
        ellipsoid = position_ellipsoid(flat)
        self.assertTrue(np.all(ellipsoid.radii > 0.0))


class EllipsoidForTest(unittest.TestCase):
    """The panel's rule: what to draw for a scan view."""

    @staticmethod
    def covariance_with_a_free_direction() -> tuple[float, ...]:
        # What the server sends for a corridor along x: the pseudo-inverse, finite, about zero along x.
        covariance = np.zeros((6, 6))
        covariance[:3, :3] = np.diag([1e-20, 4e-6, 9e-6])
        covariance[3:, 3:] = np.eye(3) * 1e-8
        return tuple(covariance.reshape(-1))

    def test_a_degenerate_scan_draws_nothing(self) -> None:
        covariance = self.covariance_with_a_free_direction()
        # The finite block alone would give a flat ellipsoid along the free direction ...
        flat = position_ellipsoid(np.asarray(covariance).reshape(6, 6), exaggeration=100.0)
        self.assertLess(np.min(flat.radii), 1e-3)
        # ... which the panel's rule refuses, flagged degenerate or with an infinite sigma.
        degenerate = ScanView(valid=True, degenerate=True, sigma_position_m=math.inf, sensor_covariance=covariance)
        self.assertIsNone(ellipsoid_for(ConfidenceView(degenerate, None), 100.0))
        flagged_only = ScanView(valid=True, degenerate=True, sigma_position_m=0.003, sensor_covariance=covariance)
        self.assertIsNone(ellipsoid_for(ConfidenceView(flagged_only, None), 100.0))
        infinite_only = ScanView(valid=True, sigma_position_m=math.inf, sensor_covariance=covariance)
        self.assertIsNone(ellipsoid_for(ConfidenceView(infinite_only, None), 100.0))

    def test_a_well_constrained_scan_draws_its_ellipsoid(self) -> None:
        covariance = np.zeros((6, 6))
        covariance[:3, :3] = np.diag([1e-6, 4e-6, 9e-6])
        scan = ScanView(valid=True, sigma_position_m=0.003, sensor_covariance=tuple(covariance.reshape(-1)))
        ellipsoid = ellipsoid_for(ConfidenceView(scan, None), 100.0)
        np.testing.assert_allclose(np.sort(ellipsoid.radii), [0.3, 0.6, 0.9], rtol=1e-9)

    def test_no_valid_scan_draws_nothing(self) -> None:
        self.assertIsNone(ellipsoid_for(ConfidenceView(), 100.0))
        self.assertIsNone(ellipsoid_for(ConfidenceView(ScanView(valid=False), None), 100.0))


class FakeSlam(slam_pb2_grpc.SlamServiceServicer):
    def __init__(self) -> None:
        self.status = slam_pb2.SlamStatus()

    def GetStatus(self, request, context):  # noqa: N802  (gRPC method name)
        return self.status


class MonitorTest(unittest.TestCase):
    def test_reports_the_confidence_and_its_disappearance(self) -> None:
        slam = FakeSlam()
        server = grpc.server(futures.ThreadPoolExecutor(max_workers=2))
        slam_pb2_grpc.add_SlamServiceServicer_to_server(slam, server)
        port = server.add_insecure_port("127.0.0.1:0")
        server.start()
        channel = grpc.insecure_channel(f"127.0.0.1:{port}")
        stop = threading.Event()
        views: list[ConfidenceView] = []
        changed = threading.Condition()

        def on_confidence(view: ConfidenceView) -> None:
            with changed:
                views.append(view)
                changed.notify_all()

        try:
            monitor = SensorStatusMonitor(
                slam_pb2_grpc.SlamServiceStub(channel),
                lambda *_: None,
                poll_interval=0.05,
                rpc_timeout=1.0,
                on_confidence=on_confidence,
            )
            monitor.start(stop.is_set, stop.wait)
            self.assertEqual(views[0], ConfidenceView())  # once at start, absent
            slam.status = full_status()
            with changed:
                self.assertTrue(changed.wait_for(lambda: views[-1].present, 6.0), views)
            self.assertEqual(views[-1].scan.scan, 42)
            # A reset on the server: both parts absent again, the folder hides.
            slam.status = slam_pb2.SlamStatus()
            with changed:
                self.assertTrue(changed.wait_for(lambda: not views[-1].present, 6.0), views)
        finally:
            stop.set()
            channel.close()
            server.stop(grace=None)


if __name__ == "__main__":
    unittest.main()
