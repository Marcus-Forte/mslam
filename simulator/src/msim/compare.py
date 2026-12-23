"""Compare an estimated trajectory with the ground-truth log.

The estimate's frame is mslam's: origin at the first sensor pose, yaw 0, z up. For a
level start that is `T0^-1 * T_gt`; the general case used here keeps the world z axis
and removes only the initial yaw and position:  p_est = Rz(-yaw0)(p - p0),  R_est = Rz(-yaw0) R.
mslam's Euler angles are R = Rx(roll) Ry(pitch) Rz(yaw) (Transform.hh), not the aerospace ZYX.
"""

from __future__ import annotations

import math
import os
import re
from dataclasses import dataclass

import numpy as np

from .geometry import rot_from_quat, rot_z, rpy_from_rot, so3_log
from .tum import read_tum, write_tum


@dataclass
class Trajectory:
    t_ns: np.ndarray
    p: np.ndarray     # (N,3)
    R: np.ndarray     # (N,3,3)


def load_gt(path: str) -> Trajectory:
    d = np.genfromtxt(path, delimiter=",", names=True)
    q = np.stack([d["qw"], d["qx"], d["qy"], d["qz"]], -1)
    return Trajectory(d["timestamp_ns"].astype(np.int64), np.stack([d["x"], d["y"], d["z"]], -1), rot_from_quat(q))


def mslam_euler_to_rot(rx: float, ry: float, rz: float) -> np.ndarray:
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rx @ Ry @ Rz


def load_bench_trajectory(path: str) -> Trajectory:
    """`bench_slam --trajectory` CSV (timestamp_ns,x,y,z,roll,pitch,yaw,...)."""
    d = np.genfromtxt(path, delimiter=",", names=True)
    R = np.stack([mslam_euler_to_rot(a, b, c) for a, b, c in zip(d["roll"], d["pitch"], d["yaw"])])
    return Trajectory(d["timestamp_ns"].astype(np.int64), np.stack([d["x"], d["y"], d["z"]], -1), R)


@dataclass
class Estimate:
    """An estimated trajectory as read from a file."""
    traj: Trajectory
    kind: str                 # "csv" (bench_slam --trajectory) or "tum"
    offset_ns: int            # estimate stamp + offset = ground-truth stamp
    header: list[str]         # the `#` lines of a TUM file


# bench_slam --trajectory is stamped with the scan's FIRST point (header.timestamp); the ground truth and the TUM
# rows with the LAST one (ImuScanSynchronizer::scanEndTimestamp, ScanRecord::stamp_ns): 9599 points at 200 kHz.
CSV_OFFSET_NS = 47_995_000


def load_estimate(path: str) -> Estimate:
    """Reads a `bench_slam --trajectory` CSV or a TUM file, told apart by content like dense_cloud does."""
    with open(path) as f:
        first = next((ln.strip() for ln in f if ln.strip() and not ln.lstrip().startswith("#")), "")
    if "," in first and "timestamp_ns" in first:
        return Estimate(load_bench_trajectory(path), "csv", CSV_OFFSET_NS, [])
    tum = read_tum(path)
    return Estimate(Trajectory(tum.t_ns, tum.p, tum.R), "tum", 0, tum.header)


def anchor_frame(gt: Trajectory, anchor_p: np.ndarray, anchor_yaw: float) -> Trajectory:
    """`gt` seen from a frame at `anchor_p` with the world z axis and the heading `anchor_yaw`."""
    A = rot_z(-anchor_yaw)
    return Trajectory(gt.t_ns, (gt.p - anchor_p) @ A.T, np.einsum("ij,njk->nik", A, gt.R))


def gt_in_slam_frame(gt: Trajectory, anchor: Trajectory | None = None) -> Trajectory:
    """mslam's mapping frame: origin at the first pose of `anchor` (default: `gt` itself), yaw 0, z up."""
    anchor = gt if anchor is None else anchor
    _, _, yaw0 = rpy_from_rot(anchor.R[0])
    return anchor_frame(gt, anchor.p[0], yaw0)


def reference_frame(gt: Trajectory, frame: str = "first", frame_of: Trajectory | None = None) -> Trajectory:
    """The ground truth in the frame the estimate lives in: `first` (own first pose, a mapping run), `world`
    (unchanged: a map built in world coordinates) or, with `frame_of`, the first-pose frame of another log."""
    if frame_of is not None:
        return gt_in_slam_frame(gt, frame_of)
    if frame == "world":
        return gt
    if frame == "first":
        return gt_in_slam_frame(gt)
    raise ValueError(f"unknown frame {frame!r} (first or world)")


def gt_to_tum(gt_csv: str, out_path: str, frame: str = "world") -> int:
    """Writes a `--gt-log` file as a TUM trajectory; returns the number of rows.

    The log's pose is the sensor's at the scan's last point, which is the stamp of a TUM row and the pose of a
    translation-deskew trajectory, so the `# deskew = translation` line makes `dense_cloud -t` build in the matching
    mode (and not warn)."""
    gt = load_gt(gt_csv)
    ref = reference_frame(gt, frame)
    where = ("the simulator's world frame (z up, floor at z = 0)" if frame == "world" else
             "the first sensor pose of the log (origin there, heading 0, z up): mslam's mapping frame")
    write_tum(out_path, ref.t_ns, ref.p, ref.R, [
        "TUM trajectory written by msim gt-to-tum (ground truth, not an estimate)",
        "columns: timestamp x y z qx qy qz qw",
        "timestamp = time of the scan's last point, seconds",
        f"frame = {frame}: {where}",
        "pose = LiDAR sensor frame in that frame (position in m, unit quaternion)",
        f"source = {os.path.basename(gt_csv)}",
        "deskew = translation: the ground-truth pose is the sensor's at the timestamp",
    ])
    return len(gt.t_ns)


def leading_identical_rows(est: Trajectory) -> int:
    """Length of the run of identical poses at the start of an estimate.

    A localization TUM has a row for every scan, also for the scans of the init window (the sensor is still while the
    start pose is aligned): those rows all carry the accepted pose, bit for bit, while a tracked row never repeats
    its predecessor. bench_slam's `accepted_at_scan` is the same number, and is what to pass as `after_init`
    when it is known."""
    n = 1
    while n < len(est.t_ns) and np.array_equal(est.p[n], est.p[0]) and np.array_equal(est.R[n], est.R[0]):
        n += 1
    return n if n > 1 else 0


def seed_rows(header: list[str]) -> int:
    """`# seed rows = N` of a mapping TUM: its first N scans only seed the map (identity, not registered)."""
    for h in header:
        if m := re.match(r"seed rows = (\d+)", h):
            return int(m.group(1))
    return 0


@dataclass
class Errors:
    n: int                # estimate rows matched to a ground-truth row
    pos_err: np.ndarray   # m, one per matched row
    rot_err: np.ndarray   # rad
    path_length: float
    n_estimate: int = 0   # all estimate rows
    row: np.ndarray | None = None   # estimate row index of each match
    init_rows: int = 0    # estimate rows before the first tracked one (localization), 0 = no split
    init_rule: str = ""

    @property
    def n_unmatched(self) -> int:
        return self.n_estimate - self.n

    def _after(self) -> np.ndarray:
        return np.ones(self.n, bool) if self.row is None else self.row >= self.init_rows

    def stats(self, rows: str = "all") -> dict:
        """Figures of `all`, `init` (the rows before the first tracked one) or `after` (from it on) matched rows."""
        mask = {"all": np.ones(self.n, bool), "init": ~self._after(), "after": self._after()}[rows]
        pe, rot = self.pos_err[mask], self.rot_err[mask]
        if len(pe) == 0:
            return {"n": 0}
        return {"n": int(len(pe)), "pos_mean": float(pe.mean()), "pos_rms": float(np.sqrt((pe ** 2).mean())),
                "pos_max": float(pe.max()), "pos_final": float(pe[-1]), "rot_mean": float(rot.mean()),
                "rot_max": float(rot.max()), "rot_final": float(rot[-1])}

    @staticmethod
    def _line(s: dict) -> str:
        return (f"position error m: mean {s['pos_mean']:.4f} rms {s['pos_rms']:.4f} max {s['pos_max']:.4f} "
                f"final {s['pos_final']:.4f}; rotation error mrad: mean {1e3 * s['rot_mean']:.2f} "
                f"max {1e3 * s['rot_max']:.2f} final {1e3 * s['rot_final']:.2f}")

    def summary(self) -> str:
        a = self.stats("all")
        if a["n"] == 0:
            return f"0 poses matched; {self.n_estimate} estimate rows without a ground-truth match"
        text = (f"{a['n']} poses matched; {self._line(a)}; GT path length {self.path_length:.2f} m "
                f"(final drift {100 * a['pos_final'] / max(self.path_length, 1e-9):.2f} % of path)")
        text += f"\n{self.n_unmatched} of {self.n_estimate} estimate rows without a ground-truth match"
        if self.init_rows > 0:
            i, t = self.stats("init"), self.stats("after")
            text += f"\ninit rows ({self.init_rule}): {i['n']} matched" + (f"; {self._line(i)}" if i["n"] else "")
            text += f"\nafter init: {t['n']} matched" + (f"; {self._line(t)}" if t["n"] else "")
        return text


def init_split(header: list[str], est: Trajectory, after_init: int | None = None) -> tuple[int, str]:
    """How many leading estimate rows are not tracked ones, and the rule that says so (0, "": no split).

    `after_init` if given, else what the TUM header tells: a localization's repeated accepted pose, or the seed
    scans of a mapping run."""
    if after_init is not None:
        return after_init, f"first {after_init} rows, given"
    if any(h.startswith("frame = map (localized against") for h in header):
        rows = leading_identical_rows(est)
        return rows, f"first {rows} rows, the repeated accepted pose"
    rows = seed_rows(header)
    if rows > 0:
        return rows, f"first {rows} rows, the mapping's seed scans at the identity"
    return 0, ""


def compare(gt: Trajectory, est: Estimate | Trajectory, est_offset_ns: int | None = None, frame: str = "first",
            frame_of: Trajectory | None = None, after_init: int | None = None) -> Errors:
    """Match each estimate row to the GT row at `stamp + offset` and measure the pose errors in the frame of the estimate.

    The offset is the estimate's own (47.995 ms for the bench_slam CSV, stamped with the first point, 0 for a TUM
    file, stamped with the last point like the ground truth) unless `est_offset_ns` is given. `frame` and `frame_of`
    choose the ground truth's frame, see `reference_frame`. `after_init` is the number of leading estimate rows that
    belong to the localization's init window or to the mapping's seed scans (None: see `init_split`; 0: no split)."""
    header: list[str] = []
    if isinstance(est, Estimate):
        header, offset, traj = est.header, est.offset_ns, est.traj
    else:
        offset, traj = CSV_OFFSET_NS, est
    if est_offset_ns is not None:
        offset = est_offset_ns
    ref = reference_frame(gt, frame, frame_of)
    idx = {int(t): i for i, t in enumerate(ref.t_ns)}
    pairs = [(i, idx[int(t) + offset]) for i, t in enumerate(traj.t_ns) if int(t) + offset in idx]
    if not pairs:
        raise ValueError("no timestamps in common between the estimate and the ground truth")
    ei, gi = (np.array(a) for a in zip(*pairs))
    perr = np.linalg.norm(traj.p[ei] - ref.p[gi], axis=1)
    rerr = np.array([np.linalg.norm(so3_log(ref.R[g].T @ traj.R[e])) for e, g in zip(ei, gi)])
    path = float(np.linalg.norm(np.diff(ref.p, axis=0), axis=1).sum())
    init, rule = init_split(header, traj, after_init)
    return Errors(len(pairs), perr, rerr, path, len(traj.t_ns), ei, init, rule)
