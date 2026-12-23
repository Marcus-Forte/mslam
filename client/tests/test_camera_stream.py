"""Camera stream: against a real in-process gRPC `CameraService` on an ephemeral port."""

import queue
import threading
import time
import unittest
from collections.abc import Callable
from concurrent import futures

import cv2
import grpc
import numpy as np

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

from camera_stream import IDLE_GRACE_SEC, CameraState, CameraStream  # noqa: E402
from camera_view import CameraView  # noqa: E402
from proto_gen import camera_pb2, camera_pb2_grpc  # noqa: E402

S = CameraState
END = object()


def jpeg_of(value: int, width: int = 32, height: int = 24) -> bytes:
    ok, data = cv2.imencode(".jpg", np.full((height, width, 3), value, dtype=np.uint8))
    assert ok
    return data.tobytes()


def make_frame(sequence: int, value: int = 0, data: bytes | None = None, encoding: int = camera_pb2.MJPEG):
    frame = camera_pb2.CameraStreamReply(
        width=32, height=24, encoding=encoding, image_data=jpeg_of(value) if data is None else data
    )
    frame.header.sequence_number = sequence
    return frame


class FakeCamera(camera_pb2_grpc.CameraServiceServicer):
    """Sends what the test puts in `frames`; END ends the stream."""

    def __init__(self) -> None:
        self.frames: queue.Queue = queue.Queue()
        self.requests: list[camera_pb2.CameraStreamRequest] = []
        self.opened = threading.Semaphore(0)

    def getCameraFrame(self, request, context):  # noqa: N802  (gRPC method name)
        self.requests.append(request)
        self.opened.release()
        while context.is_active():
            try:
                frame = self.frames.get(timeout=0.02)
            except queue.Empty:
                continue
            if frame is END:
                return
            yield frame


class NoCamera(camera_pb2_grpc.CameraServiceServicer):
    def getCameraFrame(self, request, context):  # noqa: N802
        context.abort(grpc.StatusCode.UNAVAILABLE, "Camera not available")


class TooManyClients(camera_pb2_grpc.CameraServiceServicer):
    def getCameraFrame(self, request, context):  # noqa: N802
        context.abort(grpc.StatusCode.RESOURCE_EXHAUSTED, "too many clients")


class OldServer(camera_pb2_grpc.CameraServiceServicer):
    """The inherited method answers UNIMPLEMENTED."""


def start_server(servicer, port: int = 0) -> tuple[grpc.Server, int]:
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=4))
    camera_pb2_grpc.add_CameraServiceServicer_to_server(servicer, server)
    port = server.add_insecure_port(f"127.0.0.1:{port}")
    server.start()
    return server, port


class CameraStreamTest(unittest.TestCase):
    def setUp(self) -> None:
        self.servers: list[grpc.Server] = []
        self.streams: list[CameraStream] = []

    def tearDown(self) -> None:
        for stream in self.streams:
            stream.stop()
        for server in self.servers:
            server.stop(grace=None).wait()

    def serve(self, servicer, port: int = 0) -> tuple[grpc.Server, int]:
        server, port = start_server(servicer, port)
        self.servers.append(server)
        return server, port

    def stream_to(self, port: int) -> CameraStream:
        stream = CameraStream(f"127.0.0.1:{port}", reconnect_delay=0.05, connect_timeout=0.5)
        self.streams.append(stream)
        stream.start()
        return stream

    def wait(self, condition: Callable[[], bool], what: str, timeout: float = 8.0) -> None:
        deadline = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), deadline, f"no {what} within {timeout} s")
            time.sleep(0.005)

    def wait_state(self, stream: CameraStream, state: CameraState) -> None:
        self.wait(lambda: stream.snapshot().state is state, f"{state}, is {stream.snapshot().state}")

    def test_frames_arrive_in_order_and_the_newest_wins(self) -> None:
        camera = FakeCamera()
        _, port = self.serve(camera)
        stream = self.stream_to(port)
        shown: list[np.ndarray] = []
        view = CameraView(stream, shown.append, lambda _: None, lambda _: None)

        for index, value in enumerate((10, 60, 110)):
            camera.frames.put(make_frame(index, value))
            self.wait(lambda: stream.snapshot().serial == index + 1, "frame")
            view.tick()
        self.assertEqual([int(image[0, 0, 0]) for image in shown], [10, 60, 110])

        # Several frames between two ticks: only the last one is shown.
        for index, value in enumerate((150, 200, 250)):
            camera.frames.put(make_frame(3 + index, value))
        self.wait(lambda: stream.snapshot().serial == 6, "burst")
        view.tick()
        view.tick()
        self.assertEqual([int(image[0, 0, 0]) for image in shown], [10, 60, 110, 250])
        self.assertEqual(camera.requests[0].max_queued_samples, 1)

    def test_state_is_idle_while_the_server_is_silent_and_streaming_with_frames(self) -> None:
        camera = FakeCamera()
        _, port = self.serve(camera)
        stream = self.stream_to(port)
        self.wait_state(stream, S.IDLE)
        camera.frames.put(make_frame(0))
        self.wait_state(stream, S.STREAMING)

    def test_reconnects_after_the_stream_ends(self) -> None:
        camera = FakeCamera()
        _, port = self.serve(camera)
        stream = self.stream_to(port)
        self.assertTrue(camera.opened.acquire(timeout=5))
        camera.frames.put(END)
        self.assertTrue(camera.opened.acquire(timeout=5), "no second call")
        camera.frames.put(make_frame(0))
        self.wait_state(stream, S.STREAMING)

    def test_reconnects_after_the_server_restarts(self) -> None:
        camera = FakeCamera()
        server, port = self.serve(camera)
        stream = self.stream_to(port)
        camera.frames.put(make_frame(7, 40))
        self.wait_state(stream, S.STREAMING)

        server.stop(grace=None).wait()
        self.wait_state(stream, S.UNREACHABLE)
        self.assertEqual(stream.snapshot().serial, 1)  # the last frame is kept

        restarted = FakeCamera()
        restarted.frames.put(make_frame(0, 90))  # sequence numbers start again
        self.serve(restarted, port)
        self.wait(lambda: stream.snapshot().serial == 2, "frame from the new server")
        self.assertIs(stream.snapshot().state, S.STREAMING)

    def test_server_without_a_camera(self) -> None:
        server, port = self.serve(NoCamera())
        stream = self.stream_to(port)
        self.wait_state(stream, S.NO_CAMERA)
        self.assertIn("Camera not available", stream.snapshot().detail)
        time.sleep(0.3)  # retries do not flap the state
        self.assertIs(stream.snapshot().state, S.NO_CAMERA)

    def test_older_server_without_the_service(self) -> None:
        _, port = self.serve(OldServer())
        stream = self.stream_to(port)
        self.wait_state(stream, S.NO_CAMERA)
        self.assertIn("no CameraService", stream.snapshot().detail)

    def test_other_errors_are_shown_with_their_code(self) -> None:
        _, port = self.serve(TooManyClients())
        stream = self.stream_to(port)
        self.wait_state(stream, S.ERROR)
        self.assertIn("RESOURCE_EXHAUSTED", stream.snapshot().detail)

    def test_nothing_listening_is_unreachable(self) -> None:
        server, port = start_server(FakeCamera())
        server.stop(grace=None).wait()
        self.wait_state(self.stream_to(port), S.UNREACHABLE)

    def test_bad_frames_are_skipped_counted_and_logged_once(self) -> None:
        camera = FakeCamera()
        _, port = self.serve(camera)
        stream = self.stream_to(port)
        shown: list[np.ndarray] = []
        view = CameraView(stream, shown.append, lambda _: None, lambda _: None)

        with self.assertLogs("camera_stream", level="WARNING") as logs:
            camera.frames.put(make_frame(0, data=b"not a jpeg"))
            camera.frames.put(make_frame(1, data=jpeg_of(5)[:-20]))  # truncated
            camera.frames.put(make_frame(2, encoding=camera_pb2.RGB8))
            self.wait(lambda: stream.snapshot().rejected == 3, "3 rejected")
            # Both markers present, nothing decodable between them: found when it is decoded.
            camera.frames.put(make_frame(3, data=b"\xff\xd8garbage\xff\xd9"))
            self.wait(lambda: stream.snapshot().serial == 1, "frame")
            view.tick()
        self.assertEqual(stream.snapshot().rejected, 4)
        self.assertEqual(shown, [])
        self.assertEqual(len([line for line in logs.output if "skipping" in line]), 1)

        camera.frames.put(make_frame(4, 80))
        self.wait(lambda: stream.snapshot().serial == 2, "good frame")
        view.tick()
        self.assertEqual(int(shown[-1][0, 0, 0]), 80)

    def test_a_frame_above_grpcs_default_limit_is_received(self) -> None:
        camera = FakeCamera()
        _, port = self.serve(camera)
        stream = self.stream_to(port)
        padded = jpeg_of(1)[:-2] + bytes(5 * 1024 * 1024) + b"\xff\xd9"
        camera.frames.put(make_frame(0, data=padded))
        self.wait(lambda: stream.snapshot().serial == 1, "large frame")

    def test_rate_is_that_of_arrival(self) -> None:
        camera = FakeCamera()
        _, port = self.serve(camera)
        stream = self.stream_to(port)
        self.assertIsNone(stream.snapshot().rate_hz)
        for index in range(10):
            frame = make_frame(index)
            frame.header.timestamp = index  # the sensor's clock plays no part
            camera.frames.put(frame)
            time.sleep(0.05)
        self.wait(lambda: stream.snapshot().serial == 10, "10 frames")
        rate = stream.snapshot().rate_hz
        self.assertIsNotNone(rate)
        self.assertGreater(rate, 10.0)  # sleep never returns early, so at most 20 Hz; a loaded host only lowers it
        self.assertLess(rate, 21.0)

    def test_frames_are_read_as_they_come_from_the_start(self) -> None:
        camera = FakeCamera()
        camera.frames.put(make_frame(0))
        _, port = self.serve(camera)
        stream = self.stream_to(port)
        self.wait(lambda: stream.snapshot().serial == 1, "first frame")
        start = time.monotonic()
        camera.frames.put(make_frame(1))
        self.wait(lambda: stream.snapshot().serial == 2, "second frame")
        # Not held back by the grace period after which a silent call counts as connected.
        self.assertLess(time.monotonic() - start, IDLE_GRACE_SEC / 2)

    def test_stop_while_blocked_in_a_read(self) -> None:
        camera = FakeCamera()
        _, port = self.serve(camera)
        stream = self.stream_to(port)
        self.wait_state(stream, S.IDLE)
        start = time.monotonic()
        stream.stop()
        self.assertLess(time.monotonic() - start, 2.0)
        self.assertFalse(stream.running)

    def test_stop_while_connecting_and_while_waiting_to_retry(self) -> None:
        server, port = start_server(FakeCamera())
        server.stop(grace=None).wait()
        for reconnect_delay, connect_timeout in ((0.05, 30.0), (30.0, 0.05)):
            stream = CameraStream(f"127.0.0.1:{port}", reconnect_delay, connect_timeout)
            stream.start()
            time.sleep(0.3)
            stream.stop()
            self.assertFalse(stream.running)


if __name__ == "__main__":
    unittest.main()
