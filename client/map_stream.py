"""The gRPC side of the map stream: one `StreamMap` call applied to a `MapStore`.

Kept apart from the store (no gRPC there) and from the renderer (no viser here). The caller owns the channel, the
reconnect policy and the threads.
"""

import logging
from collections.abc import Callable
from typing import Any

from map_store import MapChange, MapStore
from proto_gen import slam_pb2
from resumable_stream import StreamEnd, consume_stream

logger = logging.getLogger(__name__)


def stream_map(
    stub: Any,
    store: MapStore,
    on_change: Callable[[MapChange], None] | None = None,
    should_stop: Callable[[], bool] = lambda: False,
) -> StreamEnd:
    """Open one `StreamMap` from the store's resume position and apply chunks until it ends.

    `on_change` is called after each applied chunk. A gRPC error propagates (the caller reconnects and the next
    request carries the store's `(epoch, next_offset)`), except UNIMPLEMENTED, which becomes `ServerTooOldError`.
    """
    epoch, next_offset = store.resume_position
    request = slam_pb2.MapStreamRequest(epoch=epoch, start_offset=next_offset)
    logger.info("Streaming map from epoch %d, offset %d", epoch, next_offset)

    def apply(chunk: slam_pb2.MapStreamChunk) -> MapChange:
        change = store.apply(chunk)
        logger.debug(
            "Map chunk epoch %d [%d, %d): %d points",
            chunk.epoch,
            chunk.first_offset,
            chunk.next_offset,
            change.appended_points,
        )
        return change

    return consume_stream("StreamMap", stub.StreamMap(request), apply, on_change, should_stop)
