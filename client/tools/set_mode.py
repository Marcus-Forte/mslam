"""Switch the SLAM server between mapping and localization: `SetMode`, then follow the outcome through `GetStatus`.

    uv run python tools/set_mode.py --server 127.0.0.1:50052 localization

The switch happens between two scans and processing goes on. Asking for the current mode is a no-op. A switch the
SLAM thread cannot do is refused with the reason in the status (the map is still seeding, nothing was published yet,
or, leaving localization, the sensor is not Tracking).

Exit status: 0 applied or no-op, 1 refused, superseded or an error answer of the server (UNAVAILABLE without an
attached control, FAILED_PRECONDITION: no run is going on, or the IMU or the LiDAR is off in the config), 2 timeout or
the server unreachable.
"""

import argparse
import sys
from pathlib import Path

import grpc

CLIENT_DIR = Path(__file__).resolve().parent.parent
if str(CLIENT_DIR) not in sys.path:
    sys.path.insert(0, str(CLIENT_DIR))

from localization_control import (  # noqa: E402
    DEFAULT_TIMEOUT_SEC,
    MODE_NAMES,
    POLL_INTERVAL_SEC,
    RequestKind,
    await_outcome,
    send_set_mode,
)
from proto_gen import slam_pb2_grpc  # noqa: E402

DEFAULT_SERVER = "127.0.0.1:50052"


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("mode", choices=sorted(MODE_NAMES), help="The mode to switch to.")
    parser.add_argument("--server", default=DEFAULT_SERVER, help="SLAM server host:port (default %(default)s).")
    parser.add_argument(
        "--timeout",
        type=float,
        default=DEFAULT_TIMEOUT_SEC,
        help="Seconds to wait for the outcome (default %(default)s).",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    with grpc.insecure_channel(args.server) as channel:
        stub = slam_pb2_grpc.SlamServiceStub(channel)
        sent = send_set_mode(stub, args.mode)
        if not isinstance(sent, int):
            print(sent.reason)
            return sent.exit_code()
        print(f"SetMode request {sent}: {args.mode}", flush=True)
        outcome = await_outcome(stub, RequestKind.SET_MODE, sent, timeout=args.timeout, poll_interval=POLL_INTERVAL_SEC)
    print(outcome.text())
    return outcome.exit_code()


if __name__ == "__main__":
    sys.exit(main())
