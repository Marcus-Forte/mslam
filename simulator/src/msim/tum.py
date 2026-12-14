"""TUM trajectories (`t x y z qx qy qz qw`), the format of mslam's `--tum` / `mslam -t` export.

mslam's reader (`readTumTrajectory`, src/slam/TumTrajectory.cc) wants exactly 8 fields per row, `t` as
`<seconds>[.<fraction>]` that it turns into integer nanoseconds without a double, strictly increasing stamps and
a unit quaternion. So stamps are formatted here from the integer ns, never from a float, and read back the same way.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, field

import numpy as np

from .geometry import quat_from_rot, rot_from_quat

NS_PER_S = 1_000_000_000


def format_stamp(t_ns: int) -> str:
    """`<seconds>.<9 digits>` from integer nanoseconds (what mslam writes)."""
    if t_ns < 0:
        raise ValueError(f"negative timestamp {t_ns}")
    s, ns = divmod(int(t_ns), NS_PER_S)
    return f"{s}.{ns:09d}"


def parse_stamp(text: str) -> int:
    """Inverse of `format_stamp`, exact: digits past the ninth fractional one round half up (as mslam does)."""
    sec, dot, frac = text.partition(".")
    if not sec.isdigit() or (dot and frac and not frac.isdigit()):
        raise ValueError(f"malformed timestamp {text!r}")
    ns = int((frac + "000000000")[:9])
    if len(frac) > 9 and frac[9] >= "5":
        ns += 1
    return int(sec) * NS_PER_S + ns


def tum_rows(t_ns: np.ndarray, p: np.ndarray, R: np.ndarray) -> list[str]:
    """One text row per pose: normalised quaternion, w >= 0, 9 decimals."""
    q = quat_from_rot(R)  # (w, x, y, z), w >= 0
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    return [f"{format_stamp(int(t))} {x:.9f} {y:.9f} {z:.9f} {qx:.9f} {qy:.9f} {qz:.9f} {qw:.9f}"
            for t, (x, y, z), (qw, qx, qy, qz) in zip(t_ns, p, q)]


def write_tum(path: str | os.PathLike, t_ns: np.ndarray, p: np.ndarray, R: np.ndarray, header: list[str]) -> None:
    """`header` lines are written after a `# ` each."""
    if len(t_ns) > 1 and not np.all(np.diff(t_ns) > 0):
        raise ValueError("timestamps must be strictly increasing (mslam's reader refuses the file)")
    with open(path, "w") as f:
        for line in header:
            f.write(f"# {line}\n")
        for row in tum_rows(t_ns, p, R):
            f.write(row + "\n")


@dataclass
class TumFile:
    t_ns: np.ndarray
    p: np.ndarray               # (N,3)
    R: np.ndarray               # (N,3,3)
    header: list[str] = field(default_factory=list)  # the `#` lines without the `# `


def read_tum(path: str | os.PathLike) -> TumFile:
    t, vals, header = [], [], []
    with open(path) as f:
        for n, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            if line.startswith("#"):
                header.append(line[1:].strip())
                continue
            tok = line.split()
            if len(tok) != 8:
                raise ValueError(f"{path}:{n}: expected 8 fields (t x y z qx qy qz qw), got {len(tok)}")
            t.append(parse_stamp(tok[0]))
            vals.append([float(v) for v in tok[1:]])
    v = np.array(vals, dtype=np.float64).reshape(-1, 7)
    q = np.stack([v[:, 6], v[:, 3], v[:, 4], v[:, 5]], -1)  # file order is qx qy qz qw
    return TumFile(np.array(t, dtype=np.int64), v[:, :3], rot_from_quat(q), header)
