"""One call of a resumable stream (`StreamMap`, `StreamKeyframes`), whose messages update a store.

The request carries the store's resume position, so the caller only has to reconnect.
"""

import enum
from collections.abc import Callable, Iterable
from typing import Any, Protocol

import grpc


class ServerTooOldError(RuntimeError):
    """The server does not implement the streaming RPC (gRPC status UNIMPLEMENTED)."""


class StreamEnd(enum.Enum):
    COMPLETED = "completed"  # the server ended the stream
    STOPPED = "stopped"  # `should_stop` returned True
    RESYNC = "resync"  # protocol violation; reconnect at once, the store now asks to start over


class Change(Protocol):
    """What applying one message did to the store."""

    @property
    def resync(self) -> bool: ...


def consume_stream[C: Change](
    rpc_name: str,
    call: Iterable[Any],
    apply: Callable[[Any], C],
    on_change: Callable[[C], None] | None,
    should_stop: Callable[[], bool],
) -> StreamEnd:
    """Apply the messages of `call` until it ends; `on_change` is called after each one.

    A call that is left early is cancelled. A gRPC error propagates, except UNIMPLEMENTED, which becomes
    `ServerTooOldError`.
    """
    try:
        for message in call:
            if should_stop():
                call.cancel()
                return StreamEnd.STOPPED
            change = apply(message)
            if on_change is not None:
                on_change(change)
            if change.resync:
                call.cancel()
                return StreamEnd.RESYNC
    except grpc.RpcError as exc:
        if exc.code() == grpc.StatusCode.UNIMPLEMENTED:
            raise ServerTooOldError(f"the server does not implement {rpc_name}") from exc
        raise
    return StreamEnd.COMPLETED
