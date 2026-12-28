"""The pose on screen: the latest pose of the stream, redrawn at a steady rate together with the followed view.

Also the browser camera, which only the reset buttons and the start of following move (see follow.py for why
following moves the scene instead).
"""

import logging
import threading
from collections.abc import Callable
from typing import Any

import numpy as np

from follow import FollowMode, FollowView
from geometry import IDENTITY, Transform, euler_xyz_to_wxyz
from proto_gen import slam_pb2

logger = logging.getLogger(__name__)

POSE_RENDER_INTERVAL_SEC = 1.0 / 30.0
"""The pose axes and the followed view are redrawn at this steady rate from the latest pose (poses arrive in
bursts, one per IMU sample, processed per scan), like rviz drawing the latest TF every frame."""
RESET_CAMERA_OFFSET = np.array([1.25, -1.25, 0.95]) * 2.0
"""Where the reset view puts the camera relative to the origin (z up, looking at the origin)."""


def pose_to_transform(pose: slam_pb2.Pose3D) -> Transform:
    rotation_wxyz = euler_xyz_to_wxyz(pose.phi, pose.omega, pose.theta).astype(np.float64)
    rotation_wxyz /= np.linalg.norm(rotation_wxyz)
    return rotation_wxyz, np.array([pose.x, pose.y, pose.z], dtype=np.float64)


class PoseView:
    """`set_latest` and `latest` may be called from any thread; `render` only from the one that runs `run`."""

    def __init__(
        self, viser_server: Any, world_frame: Any, pose_frame: Any, follow_mode: Callable[[], FollowMode]
    ) -> None:
        self._viser_server = viser_server
        self._world_frame = world_frame
        self._pose_frame = pose_frame
        self._follow_mode = follow_mode
        self._follow_view = FollowView()
        self._lock = threading.Lock()  # guards the latest pose and its version
        self._latest: Transform = IDENTITY
        self._version = 0
        self._rendered_version = -1
        self._drawn_sensor = np.zeros(3)  # where the last redraw put the sensor on screen
        self._mode = FollowMode.OFF

    def set_latest(self, pose: Transform) -> None:
        with self._lock:
            self._latest = pose
            self._version += 1

    def latest(self) -> Transform:
        with self._lock:
            return self._latest

    def world_root(self) -> Transform:
        """The `/world` frame as drawn: where following has put the world."""
        return np.asarray(self._world_frame.wxyz, dtype=np.float64), np.asarray(
            self._world_frame.position, dtype=np.float64
        )

    def run(self, shutdown: threading.Event) -> None:
        """Render at a steady rate until `shutdown`."""
        while not shutdown.wait(timeout=POSE_RENDER_INTERVAL_SEC):
            try:
                self.render()
            except Exception:
                logger.exception("Pose rendering failed")

    def render(self) -> None:
        """Draw the latest pose and the followed view, if either changed."""
        with self._lock:
            pose, version = self._latest, self._version
        new_mode = self._follow_mode()
        if new_mode is not self._mode:
            started = self._mode is FollowMode.OFF
            # Following from the first redraw on keeps the sensor at the scene's origin, where a new browser looks,
            # also when the run is already under way.
            start = IDENTITY if self._rendered_version < 0 else pose
            self._follow_view.set_mode(new_mode, start)
            self._mode = new_mode
            logger.info("Follow: %s", new_mode.value)
            if started:
                self._orbit_around(self._follow_view.on_screen(start[1]))
        elif version == self._rendered_version:
            return
        self._rendered_version = version
        root_wxyz, root_position = self._follow_view.update(pose)
        # One unit per client: the root and the axes move in the same frame, so the axes never jitter against the
        # world.
        with self._viser_server.atomic():
            self._world_frame.wxyz = root_wxyz
            self._world_frame.position = root_position
            self._pose_frame.wxyz = pose[0]
            self._pose_frame.position = pose[1]
        self._drawn_sensor = self._follow_view.on_screen(pose[1])

    def reset_camera(self) -> None:
        """Put every client's camera at the default viewpoint, looking at the origin (as drawn, so it also works
        while following)."""
        self._view_from_default(self._follow_view.on_screen(np.zeros(3)))

    def reset_camera_to_sensor(self) -> None:
        """The same around the sensor as drawn: the latest pose may be newer than the followed view."""
        self._view_from_default(self._drawn_sensor)

    def _view_from_default(self, target: np.ndarray) -> None:
        """Put every client's camera at the default viewpoint around `target` (a point of the scene, as drawn)."""
        for client in self._viser_server.get_clients().values():
            try:
                client.camera.up_direction = (0.0, 0.0, 1.0)
                client.camera.position = target + RESET_CAMERA_OFFSET
                client.camera.look_at = target
            except AssertionError:
                logger.debug("Client camera state not known yet; not resetting it")

    def _orbit_around(self, point: np.ndarray) -> None:
        """Make every client's camera orbit around `point` (rviz moves its focal point to the target frame)."""
        for client in self._viser_server.get_clients().values():
            try:
                client.camera.look_at = point
            except AssertionError:
                logger.debug("Client camera state not known yet; not moving its focal point")
