"""Follow the SLAM pose the way rviz does: by moving the scene, never the browser's camera.

Every visual (map, scan, pose axes) lives under one root frame, `/world`. Following sets that
root to `A * F(t)^-1`, where `F(t)` is the followed part of the pose and `A` is fixed when following starts, so
the followed frame stays where it is on screen and the rest of the world moves around it. The camera is left
alone, so orbiting, panning and zooming work while following and are never overwritten.

Modes (rviz equivalents in brackets):

* `Off`: the root stays where it is (no jump when following stops).
* `Position` [Orbit view with a target frame]: only the position is followed; the view keeps its orientation.
* `Position + yaw` [ThirdPersonFollower]: position and heading (yaw of the sensor's x axis about the world z);
  roll and pitch of a hand-held sensor do not swing the view.
* `Full pose`: position and full attitude (first person; shakes with every roll and pitch of the sensor).

Why not move the camera: viser animates a camera position set from the server over 50 ms but applies the look-at
at once, so the view wobbles, and the camera state the browser reports back lags behind what the server set, so
an offset read from it drags the view behind the sensor.

Pure numpy, no viser: transforms are `geometry.Transform`s.
"""

from enum import Enum

import numpy as np

from geometry import IDENTITY, Transform, apply, compose, inverse, quaternion_heading, yaw_quaternion


class FollowMode(str, Enum):
    OFF = "Off"
    POSITION = "Position"
    POSITION_YAW = "Position + yaw"
    FULL = "Full pose"


FOLLOW_MODES = tuple(m.value for m in FollowMode)


class FollowView:
    """The root transform for a stream of poses and mode changes. Not thread safe: call from one thread."""

    def __init__(self) -> None:
        self.mode = FollowMode.OFF
        self.root: Transform = IDENTITY
        self._anchor: Transform = IDENTITY
        self._heading = 0.0

    def _followed(self, pose: Transform) -> Transform:
        q, p = np.asarray(pose[0], float), np.asarray(pose[1], float)
        if self.mode is FollowMode.POSITION:
            return IDENTITY[0], p
        if self.mode is FollowMode.POSITION_YAW:
            h = quaternion_heading(q)
            if h is not None:
                self._heading = h
            return yaw_quaternion(self._heading), p
        return q / np.linalg.norm(q), p

    def set_mode(self, mode: FollowMode, pose: Transform) -> None:
        """Switch mode at `pose` without moving anything on screen."""
        self.mode = FollowMode(mode)
        if self.mode is FollowMode.OFF:
            return
        # A = root * F(t0), so root = A * F(t0)^-1 is unchanged now.
        self._anchor = compose(self.root, self._followed(pose))

    def update(self, pose: Transform) -> Transform:
        """Root transform for the latest pose."""
        if self.mode is not FollowMode.OFF:
            self.root = compose(self._anchor, inverse(self._followed(pose)))
        return self.root

    def on_screen(self, p: np.ndarray) -> np.ndarray:
        """Where a world point is drawn (in the browser's scene frame)."""
        return apply(self.root, p)
