"""Renders a `MapStore` into a viser-like scene, incrementally and at a bounded rate.

Each sealed block becomes its own point-cloud node, created once and never re-sent. The open block is one node
whose data is re-sent when it changed, so the data sent per update is bounded by the block capacity however large
the map is. The notification and flush loop is `store_renderer.StoreRenderer`'s.

Nothing here imports viser: `scene` only needs `add_point_cloud(name, points, colors, point_size=, point_shape=)`
returning a handle with `points`, `colors` and `remove()`.
"""

import contextlib
from typing import Any

import numpy as np

from map_store import MapSnapshot, MapStore
from store_renderer import POINT_SHAPE, Atomic, StoreRenderer

DEFAULT_NODE_PREFIX = "/slam/map"


class MapRenderer(StoreRenderer[MapSnapshot]):
    FAILURE_MESSAGE = "Map render flush failed"

    def __init__(
        self,
        store: MapStore,
        scene: Any,
        point_size: float,
        atomic: Atomic = contextlib.nullcontext,
        node_prefix: str = DEFAULT_NODE_PREFIX,
    ) -> None:
        """Nodes are named `<node_prefix>/block_<i>` and `<node_prefix>/open`."""
        super().__init__(store, scene, point_size, atomic, node_prefix)
        # Only the flushing thread touches these.
        self._sealed_nodes: list[Any] = []
        self._open_node: Any = None

    def _draw(self, snapshot: MapSnapshot) -> None:
        for block in snapshot.sealed[len(self._sealed_nodes) :]:
            self._sealed_nodes.append(
                self._add_node(f"{self._node_prefix}/block_{block.index}", block.points, block.colors)
            )
        self._update_open(snapshot.open_points, snapshot.open_colors)

    def _add_node(self, name: str, points: np.ndarray, colors: np.ndarray) -> Any:
        return self._scene.add_point_cloud(
            name=name, points=points, colors=colors, point_size=self._point_size, point_shape=POINT_SHAPE
        )

    def clear(self) -> None:
        """Remove every node (the store is untouched)."""
        for node in self._sealed_nodes:
            node.remove()
        self._sealed_nodes = []
        if self._open_node is not None:
            self._open_node.remove()
            self._open_node = None

    def _update_open(self, points: np.ndarray, colors: np.ndarray) -> None:
        if self._open_node is None:
            if len(points) > 0:
                self._open_node = self._add_node(f"{self._node_prefix}/open", points, colors)
            return
        # Points and colors are separate property updates in viser (no single-message update, still so in 1.1.1), so group them
        # in one atomic window: a browser applies both or neither, never arrays of different lengths.
        with self._atomic():
            self._open_node.points = points
            self._open_node.colors = colors
