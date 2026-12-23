"""The viewer's scene objects: the map (or the keyframes), the live scan and the pose axes, all under `/world`."""

import numpy as np

from keyframe_renderer import KeyframeRenderer
from keyframe_store import KeyframeStore
from map_renderer import MapRenderer
from map_store import MapStore

WORLD_NODE = "/world"
"""Every visual is a child of this frame; following moves it (see follow.py)."""
SLAM_NODE = f"{WORLD_NODE}/slam"
POSE_NODE = f"{SLAM_NODE}/pose"

MAP_POINT_SIZE_SCALE = 0.2
SCAN_POINT_SIZE_SCALE = 0.2
SCAN_COLOR = np.array([0, 255, 0], dtype=np.uint8)


class ViewerScene:
    def __init__(self, viser_server, point_size: float) -> None:
        scene = viser_server.scene
        scene.set_background_image(np.zeros((1, 1, 3), dtype=np.uint8))
        self.world_frame = scene.add_frame(WORLD_NODE, show_axes=False)
        self.map_store = MapStore()
        self.map_renderer = MapRenderer(
            self.map_store,
            scene,
            point_size=point_size * MAP_POINT_SIZE_SCALE,
            atomic=viser_server.atomic,
            node_prefix=f"{SLAM_NODE}/map",
        )
        # Pose-graph strategy: one node per keyframe, placed by its pose (the stream consumers pick this path from
        # GetStatus.strategy; the map renderer above stays unused then).
        self.keyframe_store = KeyframeStore()
        self.keyframe_renderer = KeyframeRenderer(
            self.keyframe_store,
            scene,
            point_size=point_size * MAP_POINT_SIZE_SCALE,
            atomic=viser_server.atomic,
            node_prefix=f"{SLAM_NODE}/keyframes",
        )
        self._scan_cloud = scene.add_point_cloud(
            name=f"{SLAM_NODE}/scan",
            points=np.empty((0, 3), dtype=np.float32),
            colors=np.empty((0, 3), dtype=np.uint8),
            point_size=point_size * SCAN_POINT_SIZE_SCALE,
            point_shape="rounded",
        )
        self.pose_frame = scene.add_frame(
            name=POSE_NODE,
            axes_length=0.25,
            axes_radius=0.01,
            origin_radius=0.02,
            position=(0.0, 0.0, 0.0),
            wxyz=(1.0, 0.0, 0.0, 0.0),
        )

    def show_scan(self, points: np.ndarray) -> None:
        """The latest transformed scan (map frame, N x 3); empty to clear it."""
        self._scan_cloud.points = points
        self._scan_cloud.colors = np.tile(SCAN_COLOR, (len(points), 1))
