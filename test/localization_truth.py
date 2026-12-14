#!/usr/bin/env python3
"""Localization against ground truth in the simulator (docs/localization_history.md, localization Step 8).

Run it on the macOS host, from anywhere:

    uv run --project simulator python test/localization_truth.py [--container bold_lichterman] [--check]
        [--perturbed] [--record]

Host side: `msim gt-to-tum` (the ground truth as a TUM trajectory) and `msim compare` (the errors). Container side
(`docker exec <container> bash -lc 'cd /workspaces/mslam && ...'`, the repo is shared): `dense_cloud` builds the map
of the ground truth, `bench_slam` maps and localizes. Everything lands in simulator/out/localization/ (git-ignored):
the recordings and ground-truth logs of Step 0b must be there; `--record` re-records them (headless, unpaced, the
measured pattern, no noise, seed 0; byte-identical to the files of Step 0b).

What it prints, one row per run (errors after the init window, against the truth of the run):
  a   two_rooms_relocalize in the ground-truth map, the true start as the hint (world frame)
  c   the same in the SLAM-built map of the loop (pose graph), the true start in that map's frame
  d   the loop itself in the ground-truth map
  e   the loop's mapping runs, against the truth in the first-pose frame (the yardstick for what mapping gets)
  --perturbed: run (a) with hints off by 0.1 to 0.5 m and 5 to 15 deg, inside the default window

`--check` exits 1 when run (a), with either configuration, is not accepted, loses a scan, or is outside BOUND
(mean and max position error and mean rotation error of the tracked rows, and the error of the init pose).
Config: test/integration/mslam_sim.jsonc and mslam_sim_pose_graph.jsonc, the integration configs with
preprocessor.min_intensity 0 (see the note in them); the maps are built with the same one.
"""

from __future__ import annotations

import argparse
import math
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
SIM = REPO / "simulator"
OUT = SIM / "out" / "localization"
RUNS = OUT / "runs"
BENCH = "build/gcc/test/bench_slam"
DENSE = "build/gcc/dense_cloud"

CONFIG = "test/integration/mslam_sim.jsonc"
CONFIG_PG = "test/integration/mslam_sim_pose_graph.jsonc"
INTEGRATION = "test/integration/mslam.jsonc"
INTEGRATION_PG = "test/integration/mslam_pose_graph.jsonc"

LOOP_REC, LOOP_GT = OUT / "two_rooms_loop.pbscan", OUT / "loop_gt.csv"
REL_REC, REL_GT = OUT / "two_rooms_relocalize.pbscan", OUT / "relocalize_gt.csv"
GT_TUM = OUT / "loop_gt_world.tum"
GT_MAP = OUT / "loop_gt_map.ply"
SLAM_MAP = OUT / "loop_sim_pg.ply"

# Truth of the relocalize start. World frame: the scripted waypoint. Loop frame (origin at the loop's first pose
# (-2.5, 0, 1.2), heading 0): the difference of the two.
WORLD_START = (-1.0, -1.5, 1.2, math.radians(75.0))
LOOP_START = (1.5, -1.5, 0.0, math.radians(75.0))
LOOP_WORLD_START = (-2.5, 0.0, 1.2, 0.0)          # the loop's own start, for run (d)

# "Simulator error within a bound" (docs/localization_history.md, Acceptance): run (a), tracked scans after the init window, in the
# ground-truth map, noise-free simulator. Set from the first measurement (docs/localization_history.md, Step 8 result): 0.47 mm mean,
# 7.90 mm max, 0.08 mrad mean rotation, 0.10 mm init error; the bound is 3x, 1.5x, 4x and 10x of those.
BOUND = {"pos_mean_mm": 1.5, "pos_max_mm": 12.0, "rot_mean_mrad": 0.3, "init_pos_mm": 1.0}


# ---------------------------------------------------------------------------------------------------------------

def container(name: str, command: str) -> str:
    """Runs `command` in the repo inside the dev container; returns stdout. Raises with its output on failure."""
    result = subprocess.run(["docker", "exec", name, "bash", "-lc", f"cd /workspaces/mslam && {command}"],
                            capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError(f"in the container: {command}\n{result.stdout}{result.stderr}")
    return result.stdout


def rel(path: Path) -> str:
    return str(path.relative_to(REPO))


@dataclass
class Run:
    name: str
    tum: Path
    stdout: str
    localized: bool
    accepted_at: int | None = None      # 1-based scan whose window was accepted (= init rows)
    tracked: int = 0
    lost: int = 0
    reason: str = ""                    # the aligner's verdict
    state: str = ""


def bench(name: str, ctr: str, config: str, recording: Path, *, map_path: Path | None = None,
          hint: tuple[float, float, float, float] | None = None, threads: int | None = None,
          save_map: Path | None = None) -> Run:
    tum = RUNS / f"{name}.tum"
    cmd = f"{BENCH} {config} {rel(recording)} 1 --tum {rel(tum)} --log-level error"
    if map_path is not None:
        cmd += f" --map {rel(map_path)}"
    if hint is not None:
        cmd += " --initial-pose " + ",".join(f"{v:.9f}" for v in hint)
    if threads is not None:
        cmd += f" --threads {threads}"
    if save_map is not None:
        cmd += f" --save-map {rel(save_map)}"
    out = container(ctr, cmd)
    run = Run(name, tum, out, map_path is not None)
    if run.localized:
        m = re.search(r"localization: state=(\w+).*?accepted_at_scan=(\S+).*?tracked=(\d+) lost=(\d+)", out)
        a = re.search(r"localization alignment: reason=(\w+)", out)
        if not m:
            raise RuntimeError(f"no `localization:` line in the output of {cmd}\n{out}")
        run.state, run.tracked, run.lost = m.group(1), int(m.group(3)), int(m.group(4))
        run.accepted_at = None if m.group(2) == "none" else int(m.group(2))
        run.reason = a.group(1) if a else ""
    return run


def errors(run: Run, gt: Path, frame: str = "world", frame_of: Path | None = None):
    """msim compare on a run's TUM: init rows (the window of a localization, the seeds of a mapping run) apart."""
    from msim.compare import compare, load_estimate, load_gt
    est = load_estimate(str(run.tum))
    init = run.accepted_at if run.localized else None      # None: the header's seed rows
    if run.localized and run.accepted_at is None:
        return None                                        # not accepted: the TUM has no row
    return compare(load_gt(str(gt)), est, None, frame, load_gt(str(frame_of)) if frame_of else None, init)


# ---------------------------------------------------------------------------------------------------------------

def record(args) -> None:
    for trajectory, rec, gt in (("two_rooms_loop", LOOP_REC, LOOP_GT), ("two_rooms_relocalize", REL_REC, REL_GT)):
        print(f"recording {trajectory} ...", flush=True)
        subprocess.run(["uv", "run", "--project", str(SIM), "msim", "serve", "--scene", "scenes/two_rooms.yaml",
                        "--headless", "--trajectory", f"trajectories/{trajectory}.yaml", "--unpaced",
                        "--no-wait-for-clients", "--gt-log", str(gt), "--record", str(rec), "--exit-when-done",
                        "--port", "50077"], cwd=SIM, check=True, capture_output=True)


def prepare(args) -> None:
    from msim.compare import gt_to_tum
    missing = [p for p in (LOOP_REC, LOOP_GT, REL_REC, REL_GT) if not p.exists()]
    if missing:
        sys.exit("missing: " + ", ".join(rel(p) for p in missing) + "\n(re-record them with --record)")
    RUNS.mkdir(parents=True, exist_ok=True)
    if not GT_TUM.exists():
        print(f"gt-to-tum -> {rel(GT_TUM)}")
        gt_to_tum(str(LOOP_GT), str(GT_TUM), "world")
    if not GT_MAP.exists():
        print(f"building the ground-truth map {rel(GT_MAP)} (dense_cloud, 0.05 m voxels)")
        print(container(args.container, f"{DENSE} -c {CONFIG} -t {rel(GT_TUM)} -o {rel(GT_MAP)} --voxel 0.05 "
                                        f"{rel(LOOP_REC)}"))
    if not SLAM_MAP.exists():
        print(f"building the SLAM map {rel(SLAM_MAP)} (pose graph)")
        bench("loop_map", args.container, CONFIG_PG, LOOP_REC, save_map=SLAM_MAP)


# ---------------------------------------------------------------------------------------------------------------

def row(label: str, run: Run, err) -> str:
    if err is None:
        return f"{label:<34} REJECTED ({run.reason or run.state}), no pose"
    a, i = err.stats("after"), err.stats("init")
    init = f"{1e3 * i['pos_mean']:7.2f}" if i["n"] else "      -"
    return (f"{label:<34} {a['n']:5d} {err.n_unmatched:4d} {init} {1e3 * a['pos_mean']:7.2f} "
            f"{1e3 * a['pos_rms']:7.2f} {1e3 * a['pos_max']:7.2f} {1e3 * a['pos_final']:7.2f} "
            f"{1e3 * a['rot_mean']:6.2f} {1e3 * a['rot_max']:6.2f}  lost {run.lost}" if run.localized else
            f"{label:<34} {a['n']:5d} {err.n_unmatched:4d} {init} {1e3 * a['pos_mean']:7.2f} "
            f"{1e3 * a['pos_rms']:7.2f} {1e3 * a['pos_max']:7.2f} {1e3 * a['pos_final']:7.2f} "
            f"{1e3 * a['rot_mean']:6.2f} {1e3 * a['rot_max']:6.2f}")


HEADER = (f"{'run':<34} {'rows':>5} {'unm':>4} {'init mm':>7} {'mean mm':>7} {'rms mm':>7} {'max mm':>7} "
          f"{'fin mm':>7} {'rot mean':>6} {'rot max':>6}  (position mm, rotation mrad; rows after init)")


def perturbed_hints():
    """(label, hint) in the world frame: the true start off by `d` m towards `dir` degrees and `h` degrees of heading."""
    x, y, z, heading = WORLD_START
    cases = [(0.10, 45, 0), (0.25, 180, 0), (0.25, 90, 0), (0.50, 0, 0), (0.50, 135, 0), (0.50, 270, 0),
             (0, 0, 5), (0, 0, -5), (0, 0, 10), (0, 0, -10), (0, 0, 15), (0, 0, -15),
             (0.10, 90, 5), (0.25, 45, 10), (0.25, 225, -10), (0.50, 0, 15), (0.50, 180, -15), (0.50, 90, -15)]
    for d, direction, h in cases:
        dx, dy = d * math.cos(math.radians(direction)), d * math.sin(math.radians(direction))
        yield f"{d:.2f} m @ {direction:3d} deg, {h:+3d} deg", (x + dx, y + dy, z, heading + math.radians(h))


def within_bound(err) -> list[str]:
    """What of BOUND run (a) exceeds (empty: inside)."""
    a, i = err.stats("after"), err.stats("init")
    bad = []
    if 1e3 * a["pos_mean"] > BOUND["pos_mean_mm"]:
        bad.append(f"mean position error {1e3 * a['pos_mean']:.2f} mm > {BOUND['pos_mean_mm']} mm")
    if 1e3 * a["pos_max"] > BOUND["pos_max_mm"]:
        bad.append(f"max position error {1e3 * a['pos_max']:.2f} mm > {BOUND['pos_max_mm']} mm")
    if 1e3 * a["rot_mean"] > BOUND["rot_mean_mrad"]:
        bad.append(f"mean rotation error {1e3 * a['rot_mean']:.2f} mrad > {BOUND['rot_mean_mrad']} mrad")
    if i["n"] and 1e3 * i["pos_mean"] > BOUND["init_pos_mm"]:
        bad.append(f"init pose error {1e3 * i['pos_mean']:.2f} mm > {BOUND['init_pos_mm']} mm")
    return bad


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--container", default="bold_lichterman", help="the running dev container (repo at /workspaces/mslam)")
    ap.add_argument("--check", action="store_true", help="exit 1 when run (a) is not accepted or exceeds BOUND")
    ap.add_argument("--perturbed", action="store_true", help="also run (a) with perturbed hints")
    ap.add_argument("--record", action="store_true", help="re-record the recordings and ground-truth logs")
    args = ap.parse_args()

    if args.record:
        record(args)
    prepare(args)
    ctr = args.container
    failures: list[str] = []
    print("\n" + HEADER)

    # (a) the true start in the ground-truth map, both configurations; at 1 and 4 threads the TUM must not change
    for tag, config in (("a", CONFIG), ("a-pg", CONFIG_PG)):
        run = bench(tag, ctr, config, REL_REC, map_path=GT_MAP, hint=WORLD_START)
        err = errors(run, REL_GT, "world")
        print(row(f"({tag}) relocalize in the truth map", run, err))
        if err is None or run.lost or err.n_unmatched:
            failures.append(f"({tag}) not accepted ({run.reason or run.state}), or scans lost or unmatched")
        elif bad := within_bound(err):
            failures += [f"({tag}) {b}" for b in bad]
    four = bench("a_t4", ctr, CONFIG, REL_REC, map_path=GT_MAP, hint=WORLD_START, threads=4)
    same = (RUNS / "a.tum").read_bytes() == four.tum.read_bytes()
    print(f"    (a) at --threads 4: TUM {'byte-identical to' if same else 'DIFFERS from'} the 1-thread run")
    if not same:
        failures.append("(a) TUM differs between 1 and 4 threads")

    # (c) the SLAM-built map: truth in the first-pose frame of the loop's log
    for tag, config in (("c", CONFIG), ("c-pg", CONFIG_PG)):
        run = bench(tag, ctr, config, REL_REC, map_path=SLAM_MAP, hint=LOOP_START)
        print(row(f"({tag}) relocalize in the SLAM map", run, errors(run, REL_GT, "first", LOOP_GT)))

    # (d) the loop in the ground-truth map
    for tag, config in (("d", CONFIG), ("d-pg", CONFIG_PG)):
        run = bench(tag, ctr, config, LOOP_REC, map_path=GT_MAP, hint=LOOP_WORLD_START)
        print(row(f"({tag}) loop in the truth map", run, errors(run, LOOP_GT, "world")))

    # (e) mapping, against the truth in the first-pose frame (rows after the 10 seed scans)
    for tag, config in (("e-odom", INTEGRATION), ("e-pg", INTEGRATION_PG), ("e-sim-odom", CONFIG),
                        ("e-sim-pg", CONFIG_PG)):
        run = bench(tag, ctr, config, LOOP_REC)
        print(row(f"({tag}) mapping, {Path(config).name}", run, errors(run, LOOP_GT, "first")))

    if args.perturbed:
        print("\nPerturbed hints, run (a), mslam_sim.jsonc (default window 0.5 m, 15 deg)")
        print(f"{'hint error':<30} {'accepted':<10} {'init mm':>8} {'init mrad':>9} {'mean mm':>8} {'rms mm':>7} "
              f"{'max mm':>7} {'final mm':>8} {'rot mean':>8} {'rot max':>8}")
        for k, (label, hint) in enumerate(perturbed_hints()):
            run = bench(f"p{k:02d}", ctr, CONFIG, REL_REC, map_path=GT_MAP, hint=hint)
            err = errors(run, REL_GT, "world")
            if err is None:
                print(f"{label:<30} no ({run.reason or run.state})")
                continue
            a, i = err.stats("after"), err.stats("init")
            print(f"{label:<30} {'yes':<10} {1e3 * i['pos_mean']:8.2f} {1e3 * i['rot_mean']:9.2f} "
                  f"{1e3 * a['pos_mean']:8.2f} {1e3 * a['pos_rms']:7.2f} {1e3 * a['pos_max']:7.2f} "
                  f"{1e3 * a['pos_final']:8.2f} {1e3 * a['rot_mean']:8.2f} {1e3 * a['rot_max']:8.2f}")

    if failures:
        print("\nOUTSIDE THE BOUND:\n  " + "\n  ".join(failures))
        return 1 if args.check else 0
    if args.check:
        print(f"\nrun (a) is inside the bound: {BOUND}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
