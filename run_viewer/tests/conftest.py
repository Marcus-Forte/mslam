"""A small run folder in the format of `RunWriter` (src/slam/run/RunWriter.cc), made anew for each test."""

import json
from pathlib import Path

import numpy as np
import pytest

START_NS = 1_791_122_987_781_224_261  # a double would round it
SCAN_NS = 48_000_000
SCANS = 6
KEYFRAME_SCANS = (0, 2, 4)
QUARTER_TURN = "0.000000000,0.000000000,0.707106781,0.707106781"
JPEG = b"\xff\xd8\xff\xe0 not decoded here "
IMAGE_DELAY_NS = 60_000_000  # from the keyframe to its image: one scan and a quarter
# With what mslam's reader takes and Python's does not: comments, and a comma after the last element.
CONFIG = """{
  // a comment
  "remote_scanner": "http://not-a-comment", /* "camera_calibration": 1, */
  "camera_calibration": {
    "width": 640, "height": 480,
    "fx": 415.5, "fy": 416.5, "cx": 319.5, "cy": 239.5, // pixels
    "translation": [0.05, -0.03, 0.1], "rotation": [0.1, 0.2, 0.3,],
    "time_offset_ms": -7.5,
  },
}
"""


def stamp_ns(scan: int) -> int:
    return START_NS + scan * SCAN_NS


def write_ply(path: Path, points: np.ndarray, normals: bool = False) -> None:
    """`points` as x y z intensity; with `normals`, followed by nx ny nz."""
    if normals:
        points = np.hstack([points, np.full((len(points), 3), 0.5)])
    extra = "".join(f"property float {name}\n" for name in ("nx", "ny", "nz")) if normals else ""
    header = (
        "ply\nformat binary_little_endian 1.0\ncomment mslam frame = map\n"
        f"element vertex {len(points)}\nproperty float x\nproperty float y\nproperty float z\n"
        f"property float intensity\n{extra}end_header\n"
    )
    path.write_bytes(header.encode() + points.astype("<f4").tobytes())


def point_of_keyframe(id: int) -> list[float]:
    """Where the cloud of keyframe `id`, (c, c, c) in its own frame, is in the map: its pose is a quarter turn about z
    at (scan + 0.5, 0, 1)."""
    c = id + 0.03
    return [KEYFRAME_SCANS[id] + 0.5 - c, c, 1 + c]


def edit_info(folder: Path, **changes) -> None:
    info = json.loads((folder / "run.json").read_text())
    counts = changes.pop("counts", {})
    info.update(changes)
    info["counts"].update(counts)
    (folder / "run.json").write_text(json.dumps(info))


@pytest.fixture
def run_folder(tmp_path: Path) -> Path:
    """Three keyframes, the second without an image; scan 5 is a stretch of localization. No camera calibration."""
    folder = tmp_path / "garden"
    (folder / "keyframes").mkdir(parents=True)
    (folder / "config.jsonc").write_text('{ "camera": true }')
    (folder / "images").mkdir()
    rows = [
        f"{stamp_ns(scan) // 10**9}.{stamp_ns(scan) % 10**9:09} {scan}.5 0 1 0 0 0.707106781 0.707106781"
        for scan in range(SCANS)
    ]
    (folder / "trajectory.tum").write_text("# TUM trajectory written by mslam\n" + "\n".join(rows) + "\n")
    write_ply(folder / "map.ply", np.arange(20).reshape(5, 4), normals=True)
    keyframes = "id,timestamp_ns,x,y,z,qx,qy,qz,qw,image,image_timestamp_ns\n"
    for id, scan in enumerate(KEYFRAME_SCANS):
        write_ply(folder / "keyframes" / f"{id:04}.ply", np.full((id + 1, 4), id + 0.03))  # off the voxel faces
        image = ","
        if id != 1:
            (folder / "images" / f"{id:04}.jpg").write_bytes(JPEG + str(id).encode())
            image = f"images/{id:04}.jpg,{stamp_ns(scan) + IMAGE_DELAY_NS}"
        keyframes += f"{id},{stamp_ns(scan)},{scan}.5,0,1,{QUARTER_TURN},{image}\n"
    (folder / "keyframes.csv").write_text(keyframes)
    (folder / "edges.csv").write_text(
        "from,to,kind,x,y,z,qx,qy,qz,qw,rms,matched_fraction\n"
        f"0,1,odometry,1,0,0,{QUARTER_TURN},,\n"
        f"1,2,odometry,1,0,0,{QUARTER_TURN},,\n"
        f"0,2,loop,1,0,0,{QUARTER_TURN},0.020000,0.900000\n"
    )
    info = {
        "format_version": 3,
        "mslam_commit": "unknown",
        "strategy": "pose_graph",
        "frame": "map",
        "modes": [
            {"mode": "mapping", "first_scan_ns": stamp_ns(0)},
            {"mode": "localization", "first_scan_ns": stamp_ns(5)},
        ],
        "counts": {
            "poses": SCANS,
            "map_points": 5,
            "keyframes": 3,
            "odometry_edges": 2,
            "loop_closures": 1,
            "images": 2,
        },
    }
    (folder / "run.json").write_text(json.dumps(info))
    return folder
