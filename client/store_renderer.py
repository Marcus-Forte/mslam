"""What the renderers of a store share: changes are flagged from any thread, and one thread brings the scene up to
date at a bounded rate.

A renderer works from store snapshots (state, not deltas), so a missed or merged notification cannot leave the scene
inconsistent.
"""

import contextlib
import logging
import threading
from abc import ABC, abstractmethod
from collections.abc import Callable
from typing import Any

FLUSH_INTERVAL_SEC = 0.5
"""At most two updates per second."""
POINT_SHAPE = "rounded"

Atomic = Callable[[], contextlib.AbstractContextManager[Any]]
"""Returns a context in which scene updates reach a client as one unit (`ViserServer.atomic`)."""


class StoreRenderer[Snapshot](ABC):
    """`store.snapshot()` must have a `generation`, which changes whenever what was drawn is void."""

    FAILURE_MESSAGE = "Render flush failed"

    def __init__(
        self,
        store: Any,
        scene: Any,
        point_size: float,
        atomic: Atomic,
        node_prefix: str,
    ) -> None:
        self._store = store
        self._scene = scene
        self._point_size = point_size
        self._atomic = atomic
        self._node_prefix = node_prefix
        self._dirty = threading.Event()
        # Only the flushing thread touches this.
        self._generation: int | None = None
        self.flush_count = 0
        """Flushes that sent something."""

    def notify(self) -> None:
        """Mark the store as changed. Cheap and callable from any thread; many calls cause one flush."""
        self._dirty.set()

    def flush(self) -> bool:
        """Bring the scene up to date with the store if it changed. Returns True if anything was sent."""
        if not self._dirty.is_set():
            return False
        self._dirty.clear()
        snapshot: Snapshot = self._store.snapshot()

        if snapshot.generation != self._generation:
            self.clear()
            self._generation = snapshot.generation

        self._draw(snapshot)
        self.flush_count += 1
        return True

    def run(self, should_stop: Callable[[], bool], wait: Callable[[float], bool]) -> None:
        """Flush every `FLUSH_INTERVAL_SEC` until `wait` returns True (e.g. `Event.wait`)."""
        while not should_stop():
            if wait(FLUSH_INTERVAL_SEC):
                return
            try:
                self.flush()
            except Exception:
                # Under the renderer's own module, which names what failed.
                logging.getLogger(type(self).__module__).exception(self.FAILURE_MESSAGE)
                self._dirty.set()

    @abstractmethod
    def clear(self) -> None:
        """Remove every node (the store is untouched)."""

    @abstractmethod
    def _draw(self, snapshot: Snapshot) -> None:
        """Add and update nodes; after a change of generation there are none."""
