"""The stream consumers' own decisions: which map stream, what is logged, and the reconnect."""

import threading
import unittest
from unittest import mock

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

import stream_consumers  # noqa: E402
from proto_gen import slam_pb2  # noqa: E402
from resumable_stream import ServerTooOldError  # noqa: E402
from stream_consumers import StreamConsumers  # noqa: E402


class StatusStub:
    def __init__(self, strategy: int) -> None:
        self.strategy = strategy

    def GetStatus(self, request, timeout=None):  # noqa: N802
        return slam_pb2.SlamStatus(strategy=self.strategy)


class StreamConsumersTest(unittest.TestCase):
    def setUp(self) -> None:
        self.shutdown = threading.Event()
        self.modes: list[str] = []
        self.streams = StreamConsumers("host:1", self.shutdown, None, None, None, self.modes.append)

    def test_the_map_stream_is_chosen_once(self) -> None:
        self.assertEqual(self.streams.choose_map_mode(StatusStub(slam_pb2.SLAM_STRATEGY_POSE_GRAPH)), "keyframes")
        with self.assertLogs("stream_consumers", level="ERROR") as logs:
            self.assertEqual(self.streams.choose_map_mode(StatusStub(slam_pb2.SLAM_STRATEGY_ODOMETRY)), "keyframes")
        self.assertIn("restart the viewer", logs.output[0])
        self.assertEqual(self.modes, ["keyframes"])

    def test_a_failed_stream_is_retried_and_a_server_too_old_is_logged_once(self) -> None:
        calls = []

        def stream_once() -> None:
            calls.append(None)
            if len(calls) == 3:
                self.shutdown.set()
            raise ServerTooOldError("old")

        with mock.patch.object(stream_consumers, "RECONNECT_DELAY_SEC", 0.0):
            with self.assertLogs("stream_consumers", level="ERROR") as logs:
                self.streams.run_stream("map", stream_once)
        self.assertEqual(len(calls), 3)
        self.assertEqual(len(logs.output), 1)
        self.assertIn("too old", logs.output[0])


if __name__ == "__main__":
    unittest.main()
