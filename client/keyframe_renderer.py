"""Renders a `KeyframeStore` into a viser-like scene: one point-cloud node per keyframe.

A keyframe's points are sent once, when its node is created, in the keyframe's own frame; the node's `position` and
`wxyz` place it in the map. When the server's optimization moves keyframes, only the poses of those nodes change:
no point is re-sent. The notification and flush loop is `store_renderer.StoreRenderer`'s.

Each keyframe also gets a small coordinate axis triad (`scene.add_frame`), a sibling node placed by the same pose, so
the poses of the graph are visible even where a keyframe owns few points. The axes follow the clouds in the same
atomic window and can be hidden without being re-created (`set_axes_visible`).

Nothing here imports viser: `scene` only needs `add_point_cloud(name, points, colors, point_size=, point_shape=,
position=, wxyz=)` and `add_frame(name, show_axes=, axes_length=, axes_radius=, position=, wxyz=, visible=)`, each
returning a handle with `position`, `wxyz` and `remove()` (a frame also `visible`).
"""

import contextlib
from typing import Any

from keyframe_store import KeyframeSnapshot, KeyframeStore
from store_renderer import POINT_SHAPE, Atomic, StoreRenderer

DEFAULT_NODE_PREFIX = "/slam/keyframes"

AXES_LENGTH_M = 0.18
AXES_RADIUS_M = 0.006
"""A thin triad of about 0.2 m: visible next to a room-scale map without hiding its points."""


class KeyframeRenderer(StoreRenderer[KeyframeSnapshot]):
    FAILURE_MESSAGE = "Keyframe render flush failed"

    def __init__(
        self,
        store: KeyframeStore,
        scene: Any,
        point_size: float,
        atomic: Atomic = contextlib.nullcontext,
        node_prefix: str = DEFAULT_NODE_PREFIX,
    ) -> None:
        """A pose update of many keyframes is made in one `atomic` window, so a browser applies it all at once. Nodes
        are named `<node_prefix>/kf_<id>` (points) and `<node_prefix>/axes_<id>` (axes)."""
        super().__init__(store, scene, point_size, atomic, node_prefix)
        # Only the flushing thread touches these.
        self._nodes: list[Any] = []
        self._axes: list[Any] = []
        self._pose_versions: list[int] = []
        self._axes_visible = True  # wanted (set from any thread)
        self._axes_shown = True  # what the nodes currently have (flushing thread)
        self.pose_updates = 0
        """Node poses changed after creation (no points involved)."""

    def set_axes_visible(self, visible: bool) -> None:
        """Show or hide every keyframe axis (and the ones created later) without re-creating them. Callable from any
        thread; applied by the next flush."""
        self._axes_visible = visible
        self.notify()

    def clear(self) -> None:
        for node in (*self._nodes, *self._axes):
            node.remove()
        self._nodes = []
        self._axes = []
        self._pose_versions = []

    def _draw(self, snapshot: KeyframeSnapshot) -> None:
        self._move(snapshot)
        self._add_new(snapshot)
        self._apply_axes_visibility()

    def _move(self, snapshot: KeyframeSnapshot) -> None:
        """Place the nodes of the keyframes whose pose changed, in one atomic window."""
        moved = [
            (index, view)
            for index, view in enumerate(snapshot.keyframes[: len(self._nodes)])
            if view.pose_version != self._pose_versions[index]
        ]
        if moved:
            with self._atomic():
                for index, view in moved:
                    for node in (self._nodes[index], self._axes[index]):
                        node.position = tuple(view.position)
                        node.wxyz = tuple(view.wxyz)
                    self._pose_versions[index] = view.pose_version
            self.pose_updates += len(moved)

    def _add_new(self, snapshot: KeyframeSnapshot) -> None:
        for view in snapshot.keyframes[len(self._nodes) :]:
            self._nodes.append(
                self._scene.add_point_cloud(
                    name=f"{self._node_prefix}/kf_{view.id}",
                    points=view.points,
                    colors=view.colors,
                    point_size=self._point_size,
                    point_shape=POINT_SHAPE,
                    position=tuple(view.position),
                    wxyz=tuple(view.wxyz),
                )
            )
            self._axes.append(
                self._scene.add_frame(
                    name=f"{self._node_prefix}/axes_{view.id}",
                    show_axes=True,
                    axes_length=AXES_LENGTH_M,
                    axes_radius=AXES_RADIUS_M,
                    position=tuple(view.position),
                    wxyz=tuple(view.wxyz),
                    visible=self._axes_shown,
                )
            )
            self._pose_versions.append(view.pose_version)

    def _apply_axes_visibility(self) -> None:
        if self._axes_visible != self._axes_shown:
            self._axes_shown = self._axes_visible
            with self._atomic():
                for axes in self._axes:
                    axes.visible = self._axes_shown
