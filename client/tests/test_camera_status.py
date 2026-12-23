"""Camera relay: the status row, the choice of the image source and the panel staying hidden until reported."""

import threading
import unittest
from contextlib import nullcontext

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

from camera_panel import CameraPanel  # noqa: E402
from camera_status import CameraFeed, CameraFeedInfo, camera_feed_html, camera_info_from_status  # noqa: E402
from proto_gen import slam_pb2, slam_pb2_grpc  # noqa: E402
from sensor_status import SensorStatusMonitor  # noqa: E402
from tests.test_sensor_status import FakeSlam, start_server  # noqa: E402

import grpc  # noqa: E402


def status_with(feed: int, **fields) -> slam_pb2.SlamStatus:
    return slam_pb2.SlamStatus(camera=slam_pb2.CameraStatus(feed=feed, **fields))


class Element:
    """Stands in for a viser folder or GUI element."""

    def __init__(self, visible: bool = True) -> None:
        self.visible = visible
        self.content = ""
        self.image = None

    def __enter__(self):
        return self

    def __exit__(self, *_) -> None:
        pass


class FakeViser:
    def __init__(self) -> None:
        self.folders: list[Element] = []
        self.gui = self

    def add_folder(self, label: str, visible: bool = True) -> Element:
        self.folders.append(Element(visible))
        return self.folders[-1]

    def add_html(self, content: str) -> Element:
        return Element()

    def add_image(self, image, **_) -> Element:
        return Element(visible=False)

    def atomic(self):
        return nullcontext()


class InfoTest(unittest.TestCase):
    def test_a_server_from_before_the_relay_shows_no_row(self) -> None:
        info = camera_info_from_status(slam_pb2.SlamStatus())
        self.assertIs(info.feed, CameraFeed.ABSENT)
        self.assertFalse(info.relayed)
        self.assertEqual(camera_feed_html(info), "")

    def test_off_is_grey_and_opens_no_stream(self) -> None:
        info = camera_info_from_status(status_with(slam_pb2.CAMERA_FEED_OFF, frame_age_ms=-1))
        self.assertFalse(info.relayed)
        row = camera_feed_html(info)
        self.assertIn(CameraFeed.OFF.color, row)
        self.assertIn(": off<", row)

    def test_receiving_shows_rate_size_and_losses(self) -> None:
        status = status_with(
            slam_pb2.CAMERA_FEED_RECEIVING, rate_hz=9.96, width=640, height=480, frame_age_ms=20, frames_received=100
        )
        info = camera_info_from_status(status)
        self.assertTrue(info.relayed)
        row = camera_feed_html(info)
        self.assertIn(CameraFeed.RECEIVING.color, row)
        self.assertIn("receiving, 10.0 Hz, 640x480<", row)
        status.camera.frames_lost = 3
        self.assertIn("3 lost", camera_feed_html(camera_info_from_status(status)))

    def test_no_frames_is_amber_with_the_age_of_the_last_one_if_any(self) -> None:
        never = camera_info_from_status(status_with(slam_pb2.CAMERA_FEED_NO_FRAMES, frame_age_ms=-1))
        self.assertTrue(never.relayed)
        self.assertIn(CameraFeed.NO_FRAMES.color, camera_feed_html(never))
        self.assertIn("no frames<", camera_feed_html(never))
        stopped = camera_info_from_status(status_with(slam_pb2.CAMERA_FEED_NO_FRAMES, frame_age_ms=5200))
        self.assertIn("no frames, last one 5 s ago", camera_feed_html(stopped))

    def test_an_unknown_feed_is_not_shown(self) -> None:
        self.assertEqual(camera_info_from_status(status_with(99)), CameraFeedInfo())


class MonitorTest(unittest.TestCase):
    def test_reports_the_feed_and_hides_it_when_the_server_goes(self) -> None:
        slam = FakeSlam()
        server, port = start_server(slam)
        stop = threading.Event()
        seen: list[CameraFeedInfo] = []
        changed = threading.Condition()

        def on_camera(info: CameraFeedInfo) -> None:
            with changed:
                seen.append(info)
                changed.notify_all()

        def wait_for(feed: CameraFeed) -> None:
            with changed:
                self.assertTrue(changed.wait_for(lambda: seen[-1].feed is feed, 6.0), seen)

        with grpc.insecure_channel(f"127.0.0.1:{port}") as channel:
            monitor = SensorStatusMonitor(
                slam_pb2_grpc.SlamServiceStub(channel),
                lambda *_: None,
                poll_interval=0.05,
                rpc_timeout=1.0,
                on_camera=on_camera,
            )
            try:
                monitor.start(stop.is_set, stop.wait)
                self.assertEqual(seen, [CameraFeedInfo()])
                slam.status = status_with(slam_pb2.CAMERA_FEED_RECEIVING, width=640, height=480)
                wait_for(CameraFeed.RECEIVING)
                server.stop(grace=None).wait()
                wait_for(CameraFeed.ABSENT)
            finally:
                stop.set()
                server.stop(grace=None)


class SourceTest(unittest.TestCase):
    """What the panel opens: nothing answers on the address, so only the decision to open is checked."""

    ADDRESS = "127.0.0.1:1"

    def panel(self, wait_for_feed: bool) -> tuple[CameraPanel, Element]:
        viser = FakeViser()
        panel = CameraPanel(viser, self.ADDRESS, wait_for_feed=wait_for_feed)
        self.addCleanup(panel.close)
        return panel, viser.folders[0]

    def test_a_given_sensor_server_is_read_at_once(self) -> None:
        panel, folder = self.panel(wait_for_feed=False)
        self.assertTrue(folder.visible)
        self.assertFalse(panel._stream.running)
        panel.start()
        self.assertTrue(panel._stream.running)

    def test_the_slam_server_is_read_only_once_it_reports_a_camera(self) -> None:
        panel, folder = self.panel(wait_for_feed=True)
        panel.start()
        for feed in (CameraFeed.ABSENT, CameraFeed.OFF):
            panel.show_feed(CameraFeedInfo(feed))
        self.assertFalse(folder.visible)
        self.assertFalse(panel._stream.running)
        panel.show_feed(CameraFeedInfo(CameraFeed.NO_FRAMES))
        self.assertTrue(folder.visible)
        self.assertTrue(panel._stream.running)
        panel.show_feed(CameraFeedInfo(CameraFeed.RECEIVING))  # once is enough
        self.assertEqual(panel._stream.address, self.ADDRESS)

    def test_a_report_before_start_opens_at_start(self) -> None:
        panel, folder = self.panel(wait_for_feed=True)
        panel.show_feed(CameraFeedInfo(CameraFeed.RECEIVING))
        self.assertFalse(panel._stream.running)
        panel.start()
        self.assertTrue(folder.visible)
        self.assertTrue(panel._stream.running)

    def test_nothing_opens_after_close(self) -> None:
        panel, _ = self.panel(wait_for_feed=True)
        panel.start()
        panel.close()
        panel.show_feed(CameraFeedInfo(CameraFeed.RECEIVING))
        self.assertFalse(panel._stream.running)


if __name__ == "__main__":
    unittest.main()
