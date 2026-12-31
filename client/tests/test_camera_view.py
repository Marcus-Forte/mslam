"""Camera panel model (staleness, text, LED) with a fake stream and clock, and the viewer's `--camera` wiring."""

import sys
import threading
import unittest
from unittest import mock

import cv2
import numpy as np

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

import slam_client  # noqa: E402
import viewer  # noqa: E402
from camera_stream import CameraSnapshot, CameraState  # noqa: E402
from camera_view import CameraView, decode_mjpeg, mark_stale  # noqa: E402
from proto_gen import camera_pb2  # noqa: E402

S = CameraState
# Left half red, right half blue (BGR for the encoder), wider than high.
PICTURE_BGR = np.zeros((48, 64, 3), dtype=np.uint8)
PICTURE_BGR[:, :32] = (0, 0, 255)
PICTURE_BGR[:, 32:] = (255, 0, 0)
JPEG = cv2.imencode(".jpg", PICTURE_BGR)[1].tobytes()


class FakeStream:
    address = "<cam>:1"

    def __init__(self) -> None:
        self.state = S.CONNECTING
        self.detail = ""
        self.frame = None
        self.serial = 0
        self.arrived = None
        self.rate = None
        self.rejected = 0

    def push(self, at: float, data: bytes = JPEG) -> None:
        self.state, self.arrived = S.STREAMING, at
        self.serial += 1
        self.frame = camera_pb2.CameraStreamReply(encoding=camera_pb2.MJPEG, image_data=data)

    def snapshot(self) -> CameraSnapshot:
        return CameraSnapshot(self.state, self.detail, self.frame, self.serial, self.arrived, self.rate, self.rejected)

    def reject(self, reason: str) -> None:
        self.rejected += 1


class CameraViewTest(unittest.TestCase):
    def setUp(self) -> None:
        self.now = 100.0
        self.stream = FakeStream()
        self.images: list[np.ndarray] = []
        self.leds: list[str] = []
        self.infos: list[str] = []
        self.view = CameraView(
            self.stream, self.images.append, self.leds.append, self.infos.append, clock=lambda: self.now
        )

    def test_decodes_to_rgb_with_the_original_layout(self) -> None:
        image = decode_mjpeg(JPEG)
        self.assertEqual(image.shape, (48, 64, 3))
        self.assertGreater(int(image[24, 8, 0]), 240)  # red on the left, in the red channel
        self.assertLess(int(image[24, 8, 2]), 15)
        self.assertGreater(int(image[24, 56, 2]), 240)  # blue on the right
        self.assertIsNone(decode_mjpeg(b"nothing"))

    def test_without_a_frame_there_is_no_image(self) -> None:
        self.view.tick()
        self.assertEqual(self.images, [])
        self.assertIn("connecting", self.leds[-1])
        self.assertIn("&lt;cam&gt;:1", self.leds[-1])
        self.assertIn("no frame yet", self.infos[-1])

    def test_live_line_has_size_rate_clock_and_age(self) -> None:
        self.stream.push(self.now)
        self.stream.rate = 10.0
        self.now += 0.1
        self.view.tick()
        self.assertIn(S.STREAMING.color, self.leds[-1])
        self.assertIn("64x48, 10.0 Hz received (wall clock), age 0.1 s", self.infos[-1])

    def test_a_stopped_stream_is_marked_stale_once(self) -> None:
        self.stream.push(self.now)
        self.view.tick()
        self.now += 1.9
        self.view.tick()
        self.assertEqual(len(self.images), 1)
        self.now += 0.2
        self.view.tick()
        self.view.tick()
        self.assertEqual(len(self.images), 2)
        np.testing.assert_array_equal(self.images[1], mark_stale(self.images[0]))
        self.assertGreater(np.abs(self.images[1].astype(int) - self.images[0]).mean(), 50)
        self.assertIn("connected, no frames", self.leds[-1])
        self.assertIn("STALE, 64x48, last frame 2 s ago", self.infos[-1])
        self.now += 10.0
        self.view.tick()
        self.assertIn("last frame 12 s ago", self.infos[-1])

        self.stream.push(self.now)  # it comes back
        self.view.tick()
        np.testing.assert_array_equal(self.images[-1], self.images[0])
        self.assertIn("streaming", self.leds[-1])

    def test_a_lost_server_is_stale_at_once(self) -> None:
        self.stream.push(self.now)
        self.view.tick()
        self.stream.state = S.UNREACHABLE
        self.view.tick()
        self.assertEqual(len(self.images), 2)
        self.assertIn("unreachable", self.leds[-1])
        self.assertIn("STALE", self.infos[-1])

    def test_undecodable_frames_do_not_keep_the_image_live(self) -> None:
        self.stream.push(self.now)
        self.view.tick()
        for _ in range(3):
            self.now += 1.0
            self.stream.push(self.now, b"\xff\xd8broken\xff\xd9")
            self.view.tick()
        self.assertEqual(self.stream.rejected, 3)
        self.assertEqual(len(self.images), 2)  # the good one, then its stale version
        self.assertIn("STALE", self.infos[-1])
        self.assertIn("3 bad frames skipped", self.infos[-1])

    def test_no_camera_shows_the_servers_words(self) -> None:
        self.stream.state, self.stream.detail = S.NO_CAMERA, "Camera not available"
        self.view.tick()
        self.assertIn("server without a camera", self.leds[-1])
        self.assertIn("Camera not available", self.infos[-1])


class ViewerWiringTest(unittest.TestCase):
    def make_viewer(self, **kwargs):
        with mock.patch("viser.ViserServer") as server, mock.patch.object(viewer, "CameraPanel") as panel:
            client = viewer.SlamViewerClient("127.0.0.1:1", viser_port=0, point_size=0.03, **kwargs)
        self.addCleanup(client._grpc_channel.close)
        self.addCleanup(client._connection_monitor._channel.close)
        return client, server.return_value, panel

    def test_without_camera_the_slam_server_is_the_source_and_the_folder_waits(self) -> None:
        threads = threading.active_count()
        with mock.patch("viser.ViserServer") as server:
            client = viewer.SlamViewerClient("127.0.0.1:1", viser_port=0, point_size=0.03)
        self.addCleanup(client._grpc_channel.close)
        self.addCleanup(client._connection_monitor._channel.close)
        server.return_value.gui.add_folder.assert_any_call("Camera", visible=False)
        self.assertEqual(client._camera_panel._stream.address, "127.0.0.1:1")
        self.assertFalse(client._camera_panel._stream.running)
        self.assertEqual(threading.active_count(), threads)

    def test_with_camera_the_sensor_server_is_the_source(self) -> None:
        client, server, panel = self.make_viewer(camera_addr="host:5")
        panel.assert_called_once_with(server, "host:5", wait_for_feed=False)
        self.assertIs(client._camera_panel, panel.return_value)

    def test_camera_folder_is_above_the_folders_that_appear_later(self) -> None:
        with mock.patch("viser.ViserServer") as server, mock.patch.object(viewer, "CameraPanel") as panel:
            gui = server.return_value.gui
            order = mock.Mock()
            order.attach_mock(gui.add_button, "button")
            order.attach_mock(gui.add_checkbox, "checkbox")
            order.attach_mock(gui.add_folder, "folder")
            order.attach_mock(panel, "camera")
            client = viewer.SlamViewerClient("127.0.0.1:1", viser_port=0, point_size=0.03, camera_addr="host:5")
        self.addCleanup(client._grpc_channel.close)
        self.addCleanup(client._connection_monitor._channel.close)
        kinds = ("button", "checkbox", "folder", "camera")
        names = [f"{name} {args[0]}" for name, args, _ in order.mock_calls if name in kinds]
        camera = next(index for index, name in enumerate(names) if name.startswith("camera"))
        controls = ["button Start", "button Stop", "checkbox Raw sensor data (.pbscan)"]
        self.assertEqual(names[camera - 3 : camera], controls)
        self.assertLess(camera, names.index("folder Set pose"))

    def test_command_line(self) -> None:
        with mock.patch.object(sys, "argv", ["slam_client.py"]):
            self.assertIsNone(slam_client.parse_args().camera)
        with mock.patch.object(sys, "argv", ["slam_client.py", "--camera", "host:5"]):
            self.assertEqual(slam_client.parse_args().camera, "host:5")


if __name__ == "__main__":
    unittest.main()
