"""The pose redraw: only on a change, the camera orbit when following starts, and the camera reset."""

import contextlib
import unittest
from types import SimpleNamespace

import numpy as np

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

from follow import FollowMode  # noqa: E402
from pose_view import RESET_CAMERA_OFFSET, PoseView, pose_to_transform  # noqa: E402
from proto_gen import slam_pb2  # noqa: E402


class FakeServer:
    def __init__(self) -> None:
        self.camera = SimpleNamespace(look_at=None, position=None, up_direction=None)
        self.redraws = 0

    def atomic(self):
        self.redraws += 1
        return contextlib.nullcontext()

    def get_clients(self) -> dict:
        return {0: SimpleNamespace(camera=self.camera)}


class PoseViewTest(unittest.TestCase):
    def setUp(self) -> None:
        self.server = FakeServer()
        self.world = SimpleNamespace(wxyz=None, position=None)
        self.axes = SimpleNamespace(wxyz=None, position=None)
        self.mode = FollowMode.OFF
        self.view = PoseView(self.server, self.world, self.axes, lambda: self.mode)

    def test_it_redraws_only_after_a_new_pose_or_mode(self) -> None:
        self.view.render()
        self.view.render()
        self.assertEqual(self.server.redraws, 1)
        self.view.set_latest(pose_to_transform(slam_pb2.Pose3D(x=1.0, y=2.0, z=3.0)))
        self.view.render()
        self.view.render()
        self.assertEqual(self.server.redraws, 2)
        np.testing.assert_allclose(self.axes.position, [1.0, 2.0, 3.0])
        np.testing.assert_allclose(self.world.position, 0.0)  # not following
        self.assertIsNone(self.server.camera.look_at)

    def test_following_orbits_the_camera_once_and_moves_the_world(self) -> None:
        self.view.set_latest(pose_to_transform(slam_pb2.Pose3D(x=1.0)))
        self.view.render()
        self.mode = FollowMode.POSITION
        self.view.render()
        np.testing.assert_allclose(self.server.camera.look_at, [1.0, 0.0, 0.0])
        self.server.camera.look_at = None
        self.view.set_latest(pose_to_transform(slam_pb2.Pose3D(x=4.0)))
        self.view.render()
        np.testing.assert_allclose(self.world.position, [-3.0, 0.0, 0.0])
        np.testing.assert_allclose(self.view.world_root()[1], [-3.0, 0.0, 0.0])
        self.assertIsNone(self.server.camera.look_at)

        # The reset looks at the origin where it is drawn now.
        self.view.reset_camera()
        np.testing.assert_allclose(self.server.camera.look_at, [-3.0, 0.0, 0.0])
        np.testing.assert_allclose(self.server.camera.position, RESET_CAMERA_OFFSET + [-3.0, 0.0, 0.0])
        self.assertEqual(self.server.camera.up_direction, (0.0, 0.0, 1.0))

    def test_following_from_the_start_keeps_the_sensor_at_the_origin(self) -> None:
        self.mode = FollowMode.POSITION
        view = PoseView(self.server, self.world, self.axes, lambda: self.mode)
        # The run is already under way: its pose is there before the first redraw.
        for x in (5.0, 7.0):
            view.set_latest(pose_to_transform(slam_pb2.Pose3D(x=x, y=2.0)))
            view.render()
            np.testing.assert_allclose(self.world.position, [-x, -2.0, 0.0])
            np.testing.assert_allclose(self.axes.position, [x, 2.0, 0.0])
        np.testing.assert_allclose(self.server.camera.look_at, 0.0)


if __name__ == "__main__":
    unittest.main()
