"""Reads a saved run (readme, "Saving a run"). Nothing here knows of Rerun."""

import csv
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

FORMAT_VERSIONS = (1, 2, 3)  # 2: map.ply has normals; 3: recording.pbscan may be there

_OWNER_VOXEL_M = 0.1  # of map_keyframes()

_PLY_HEADER_END = b"end_header\n"
_PLY_PROPERTIES = ["property float x", "property float y", "property float z", "property float intensity"]
_PLY_NORMALS = ["property float nx", "property float ny", "property float nz"]


class RunError(Exception):
    """The folder is not a run this program can show; the text says why."""


@dataclass(frozen=True)
class Cloud:
    points: np.ndarray  # (N, 3) float32, m
    intensity: np.ndarray  # (N,) float32


@dataclass(frozen=True)
class Keyframe:
    id: int
    stamp_ns: int
    pose: np.ndarray  # x y z qx qy qz qw
    cloud: Path  # in the keyframe's own frame
    image: Path | None
    image_stamp_ns: int | None  # when it was taken: not at the keyframe's stamp, nor at its pose


@dataclass(frozen=True)
class Edge:
    start: int  # keyframe ids
    end: int
    loop: bool


@dataclass(frozen=True)
class Run:
    folder: Path
    info: dict  # run.json
    stamps_ns: np.ndarray  # (N,) int64, the end of each scan
    poses: np.ndarray  # (N, 7) x y z qx qy qz qw
    map: Path | None  # None: a localization run, which has no map of its own
    keyframes: list[Keyframe]
    edges: list[Edge]

    def has_images(self) -> bool:
        return any(keyframe.image for keyframe in self.keyframes)

    def pose_at(self, stamp_ns: int) -> np.ndarray:
        """Where the sensor was (x y z qx qy qz qw), between the two scans around `stamp_ns`. Before the first scan or
        after the last one it is the pose of that one."""
        after = min(int(np.searchsorted(self.stamps_ns, stamp_ns)), len(self.stamps_ns) - 1)
        before = max(after - 1, 0)
        start, end = int(self.stamps_ns[before]), int(self.stamps_ns[after])
        share = min(max((stamp_ns - start) / (end - start), 0.0), 1.0) if end > start else 0.0
        first, last = self.poses[before], self.poses[after].copy()
        if first[3:] @ last[3:] < 0:  # the same rotation, but the long way round
            last[3:] *= -1
        pose = (1 - share) * first + share * last
        pose[3:] /= np.linalg.norm(pose[3:])
        return pose

    def map_grows(self) -> bool:
        """Whether there is a map.ply that the keyframes added, one after the other. Not without keyframes, and not
        with mapping anywhere but in one stretch at the start: the file then begins with a loaded map, or a second
        back end owns voxels again."""
        mapping = [m["mode"] == "mapping" for m in self.info["modes"]]
        return self.map is not None and bool(self.keyframes) and mapping[:1] == [True] and not any(mapping[1:])

    def localization_starts_ns(self) -> list[int]:
        """The first scan of each stretch of localization, where no keyframe is open."""
        return [m["first_scan_ns"] for m in self.info["modes"] if m["mode"] == "localization" and "first_scan_ns" in m]


def read_info(run_json: Path) -> dict | None:
    """The content of a run.json; None if the file is not mslam's."""
    try:
        info = json.loads(run_json.read_bytes())
    except ValueError as error:
        raise RunError(f"{run_json}: {error}") from error
    if not isinstance(info, dict) or "format_version" not in info or "mslam_commit" not in info:
        return None
    if info["format_version"] not in FORMAT_VERSIONS:
        known = f"{FORMAT_VERSIONS[0]} to {FORMAT_VERSIONS[-1]}"
        raise RunError(f"{run_json}: format version {info['format_version']}, this program reads {known}")
    return info


def read_run(folder: Path, info: dict) -> Run:
    """The run of `folder`, whose run.json holds `info`. The clouds and images are only named, not read."""
    try:
        counts = info["counts"]
        stamps_ns, poses = _read_trajectory(folder / "trajectory.tum")
        has_graph = counts["keyframes"] > 0
        run = Run(
            folder=folder,
            info=info,
            stamps_ns=stamps_ns,
            poses=poses,
            map=folder / "map.ply" if counts["map_points"] > 0 else None,
            keyframes=_read_keyframes(folder) if has_graph else [],
            edges=_read_edges(folder / "edges.csv") if has_graph else [],
        )
        loops = sum(edge.loop for edge in run.edges)
        found = {
            "poses": len(run.poses),
            "keyframes": len(run.keyframes),
            "images": sum(keyframe.image is not None for keyframe in run.keyframes),
            "loop_closures": loops,
            "odometry_edges": len(run.edges) - loops,
        }
        for what, number in found.items():
            if number != counts[what]:
                raise RunError(f"{folder}: {number} {what} in the files, {counts[what]} in run.json")
    except (OSError, KeyError, ValueError) as error:
        raise RunError(f"{folder}: {type(error).__name__}: {error}") from error
    return run


def read_cloud(path: Path) -> Cloud:
    """A PLY in a layout mslam writes: binary, float x y z intensity, then nx ny nz (not used here) or nothing."""
    try:
        data = path.read_bytes()
    except OSError as error:
        raise RunError(str(error)) from error
    header, end, body = data.partition(_PLY_HEADER_END)
    lines = [line for line in header.decode("latin-1").splitlines() if not line.startswith("comment ")]
    if (
        not end
        or lines[:2] != ["ply", "format binary_little_endian 1.0"]
        or len(lines) < 3
        or not lines[2].startswith("element vertex ")
        or lines[3:] not in (_PLY_PROPERTIES, _PLY_PROPERTIES + _PLY_NORMALS)
    ):
        raise RunError(f"{path}: not a cloud written by mslam")
    count = int(lines[2].split()[-1])
    width = len(lines) - 3  # floats per row
    if len(body) != count * width * 4:
        raise RunError(f"{path}: {len(body)} bytes of points, {count * width * 4} expected")
    values = np.frombuffer(body, "<f4").reshape(-1, width)
    return Cloud(values[:, :3], values[:, 3])


def map_keyframes(run: Run, points: np.ndarray) -> np.ndarray:
    """For each point of map.ply the index in `run.keyframes` of the keyframe that added it, never decreasing.

    An estimate, because a run does not store it: the first keyframe with a point in the same voxel. map.ply is in
    keyframe order, so the found indices are sorted, and the points without one take theirs from their neighbours in
    the file."""
    clouds = [_in_map(keyframe.pose, read_cloud(keyframe.cloud).points) for keyframe in run.keyframes]
    owners = np.repeat(np.arange(len(clouds)), [len(cloud) for cloud in clouds])
    voxels, first = np.unique(_voxel_keys(np.concatenate(clouds)), return_index=True)
    keys = _voxel_keys(points)
    at = np.searchsorted(voxels, keys)
    seen = at < len(voxels)
    seen[seen] = voxels[at[seen]] == keys[seen]
    if not seen.any():
        return np.zeros(len(points), dtype=np.int64)
    found = np.sort(owners[first[at[seen]]])
    return np.interp(np.arange(len(points)), np.flatnonzero(seen), found).astype(np.int64)


def _in_map(pose: np.ndarray, points: np.ndarray) -> np.ndarray:
    """`points` of the frame at `pose` (x y z qx qy qz qw) in the map frame."""
    axis, w = pose[3:6], pose[6]
    twice = 2.0 * np.cross(axis, points)
    return points + w * twice + np.cross(axis, twice) + pose[:3]


def _voxel_keys(points: np.ndarray) -> np.ndarray:
    """One integer for each voxel: 21 bits for each axis."""
    cell = np.floor(points / _OWNER_VOXEL_M).astype(np.int64) + (1 << 20)
    return cell[:, 0] << 42 | cell[:, 1] << 21 | cell[:, 2]


def _read_trajectory(path: Path) -> tuple[np.ndarray, np.ndarray]:
    rows = [line.split() for line in path.read_text().splitlines() if line and not line.startswith("#")]
    stamps_ns = np.array([_stamp_ns(row[0]) for row in rows], dtype=np.int64)
    return stamps_ns, np.array([row[1:] for row in rows], dtype=np.float64).reshape(-1, 7)


def _stamp_ns(text: str) -> int:
    """ "<seconds>.<9 digits>" to integer ns: a double would lose the last digits."""
    seconds, _, fraction = text.partition(".")
    if len(fraction) != 9:
        raise ValueError(f"a stamp without 9 decimals: {text}")
    return int(seconds + fraction)


def _read_keyframes(folder: Path) -> list[Keyframe]:
    with (folder / "keyframes.csv").open(newline="") as file:
        return [
            Keyframe(
                id=int(row["id"]),
                stamp_ns=int(row["timestamp_ns"]),
                pose=np.array([row[key] for key in ("x", "y", "z", "qx", "qy", "qz", "qw")], dtype=np.float64),
                cloud=folder / "keyframes" / f"{int(row['id']):04}.ply",
                image=folder / row["image"] if row["image"] else None,
                image_stamp_ns=int(row["image_timestamp_ns"]) if row["image"] else None,
            )
            for row in csv.DictReader(file)
        ]


def _read_edges(path: Path) -> list[Edge]:
    with path.open(newline="") as file:
        return [Edge(int(row["from"]), int(row["to"]), row["kind"] == "loop") for row in csv.DictReader(file)]
