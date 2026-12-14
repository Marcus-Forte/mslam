"""Tell the SLAM server where the sensor is: `SetPose`, then follow the outcome through `GetStatus`.

    uv run python tools/set_pose.py --server 127.0.0.1:50052 --x 1.2 --y -0.5 --heading 90

Localization only: a new initialization starts at the hint, from any state (the way out of Lost and Waiting for
pose). Hold the sensor still for the window (the server collects `init_scans` still scans, then aligns them).

The tool prints the request id, then polls `GetStatus` (about 2 Hz) until the status shows the outcome of that id:
refused or superseded (with the reason), or the initialization it started ending accepted (Tracking) or rejected
(the alignment reason; the server tries `init_attempts` windows first).

Exit status: 0 accepted, 1 rejected, refused, superseded or an error answer of the server (UNAVAILABLE without a SLAM
loop, INVALID_ARGUMENT, FAILED_PRECONDITION: the mode is not localization), 2 timeout or the server unreachable.
"""

import argparse
import math
import sys
from pathlib import Path

import grpc

CLIENT_DIR = Path(__file__).resolve().parent.parent
if str(CLIENT_DIR) not in sys.path:
    sys.path.insert(0, str(CLIENT_DIR))

from localization_control import (  # noqa: E402
    DEFAULT_HEADING_SIGMA_RAD,
    DEFAULT_POSITION_SIGMA_M,
    DEFAULT_TIMEOUT_SEC,
    POLL_INTERVAL_SEC,
    PoseHint,
    RequestKind,
    await_outcome,
    send_set_pose,
)
from placement import degrees_to_radians  # noqa: E402
from proto_gen import slam_pb2_grpc  # noqa: E402

DEFAULT_SERVER = "127.0.0.1:50052"


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--server", default=DEFAULT_SERVER, help="SLAM server host:port (default %(default)s).")
    parser.add_argument("--x", type=float, required=True, help="Position x in the map frame, metres.")
    parser.add_argument("--y", type=float, required=True, help="Position y in the map frame, metres.")
    parser.add_argument(
        "--z",
        type=float,
        default=None,
        help="Height in the map frame, metres. Left out: the server keeps its current z.",
    )
    parser.add_argument(
        "--heading",
        type=float,
        required=True,
        help="Heading in DEGREES (converted to radians on the wire): the direction of the sensor's x axis in the "
        "map's horizontal plane, counter-clockwise from the map's x axis.",
    )
    parser.add_argument(
        "--position-sigma",
        type=float,
        default=DEFAULT_POSITION_SIGMA_M,
        help="Search window around (x, y), metres (default %(default)s, the config's initial_position_sigma).",
    )
    parser.add_argument(
        "--heading-sigma",
        type=float,
        default=round(math.degrees(DEFAULT_HEADING_SIGMA_RAD), 1),
        help="Search window around the heading, DEGREES (default %(default)s, the config's initial_heading_sigma "
        "of 0.26 rad); 180 or more is a full sweep.",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=DEFAULT_TIMEOUT_SEC,
        help="Seconds to wait for the outcome (default %(default)s).",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    hint = PoseHint(
        x=args.x,
        y=args.y,
        z=args.z,
        heading_rad=degrees_to_radians(args.heading),
        position_sigma_m=args.position_sigma,
        heading_sigma_rad=degrees_to_radians(args.heading_sigma),
    )
    with grpc.insecure_channel(args.server) as channel:
        stub = slam_pb2_grpc.SlamServiceStub(channel)
        sent = send_set_pose(stub, hint)
        if not isinstance(sent, int):
            print(sent.reason)
            return sent.exit_code()
        z = "current z" if hint.z is None else f"z {hint.z:g} m"
        print(
            f"SetPose request {sent}: x {hint.x:g} m, y {hint.y:g} m, {z}, heading {args.heading:g} deg "
            f"({hint.heading_rad:.4f} rad), sigmas {hint.position_sigma_m:g} m / {args.heading_sigma:g} deg",
            flush=True,
        )
        outcome = await_outcome(
            stub,
            RequestKind.SET_POSE,
            sent,
            timeout=args.timeout,
            poll_interval=POLL_INTERVAL_SEC,
            on_progress=lambda progress: print(f"  {progress.text()}", flush=True),
        )
    print(outcome.text())
    return outcome.exit_code()


if __name__ == "__main__":
    sys.exit(main())
