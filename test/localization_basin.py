#!/usr/bin/env python3
"""Basin-of-convergence probe for localizing a recording's first scans in a map.

Step 0a of the localization-only plan (docs/localization_history.md). It drives `register_scans`
(stdlib only, no numpy, so it runs in the dev container):

  sweep      the first N scans of a recording against the pose-graph map of the
             same recording (`bench_slam --save-map`), from hints that are off by
             a position and a heading error, for a grid of correspondence gates
             and map resolutions. The truth is the identity: the first scans are
             the map's own keyframe 0, inserted at the identity.
  summarize  reads the CSV of a sweep and prints markdown: the success rate per
             gate x resolution (rows = position error, columns = heading error),
             the timings, and the converged-wrong runs whose matched fraction and
             RMS look as good as a successful one (the false-accept risk).
  overlap    registers the first scans of other recordings against a map from
             hints at the identity and at headings every 45 deg, and prints the
             best matched fraction, RMS and pose per pair.

Success = final pose within 2 cm and 0.5 deg of the identity (`--max-position`,
`--max-rotation-deg`).

Example (from the repository root, inside the container)::

  build/gcc/test/bench_slam test/integration/mslam_pose_graph.jsonc \\
      test/data/living_room_garden.pbscan 1 --save-map build/localization_probe/lrg_pg.ply
  python3 test/localization_basin.py sweep --map build/localization_probe/lrg_pg.ply \\
      --out build/localization_probe/sweep.csv
  python3 test/localization_basin.py summarize build/localization_probe/sweep.csv

Caveats: the numbers are optimistic. The first scans are the map's own keyframe
0 and the registration is `ScanSequenceRegistration`'s (centroid-thinned cloud,
one 8-point-per-voxel `VoxelHashMap` target, 30 x 5 iterations), not the future
aligner's. Run times are wall-clock of one `register_scans` process (one thread)
while `--jobs` of them share the machine, so they are an upper bound.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import json
import math
import re
import statistics
import subprocess
import sys
import threading
import time
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
MAX_SEARCH_RADIUS = 8  # VoxelHashMap::kMaxAdjacentVoxels

FIELDS = [
    "gate_m", "resolution_m", "radius_voxels", "radius_clamped",
    "hint_position_m", "hint_direction_deg", "hint_heading_deg",
    "exit_code", "used_points", "matched_points", "matched_fraction",
    "rms_m", "first_round_mm", "first_round_mrad", "rounds",
    "x", "y", "z", "roll", "pitch", "yaw",
    "position_error_m", "rotation_error_deg", "success", "seconds",
]

STEP_RE = re.compile(
    r"^\[1\] .*? read=(\d+) used=(\d+) .*?"
    r"(?:matched=(\d+) \(([\d.]+)%\) rms=([\d.]+) m "
    r"first_round=([\d.]+) mm / ([\d.]+) mrad |NO CORRESPONDENCES \(prior kept\) )"
    r"pose=\[([^\]]*)\]", re.M)
ROUND_RE = re.compile(r"Registration Iteration: (\d+)/\d+")


def min_distance_of(config: Path) -> float:
    """`preprocessor.min_distance_to_center` of a mslam config (JSONC)."""
    text = config.read_text()
    match = re.search(r'"min_distance_to_center"\s*:\s*([0-9.]+)', text)
    if not match:
        raise SystemExit(f"no min_distance_to_center in {config}")
    return float(match.group(1))


def rotation_angle_deg(roll: float, pitch: float, yaw: float) -> float:
    """Angle of R = Rx(roll) * Ry(pitch) * Rz(yaw) (mslam's convention)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # trace of Rx*Ry*Rz
    trace = (cp * cy) + (cr * cy - sr * sp * sy) + (cr * cp)
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0))))


def run_registration(binary: Path, config: Path, hint: Path, map_ply: Path,
                     recording: Path, first_scans: int, min_distance: float,
                     verbose_rounds: bool = True) -> dict:
    """One `register_scans` run; returns the parsed row (without the hint)."""
    command = [str(binary), "-c", str(config), "--poses", str(hint),
               "--first-scans", str(first_scans),
               "--min-distance", repr(min_distance), str(map_ply), str(recording)]
    start = time.monotonic()
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    seconds = time.monotonic() - start
    row: dict = {"exit_code": result.returncode, "seconds": round(seconds, 3)}
    match = STEP_RE.search(result.stdout)
    if not match:
        row["error"] = (result.stderr.strip().splitlines() or ["no output"])[-1]
        return row
    row["used_points"] = int(match.group(2))
    if match.group(3) is not None:
        row["matched_points"] = int(match.group(3))
        row["matched_fraction"] = row["matched_points"] / max(row["used_points"], 1)
        row["rms_m"] = float(match.group(5))
        row["first_round_mm"] = float(match.group(6))
        row["first_round_mrad"] = float(match.group(7))
    pose = [float(v) for v in match.group(8).split()]
    row.update(zip(["x", "y", "z", "roll", "pitch", "yaw"], pose))
    rounds = [int(m) for m in ROUND_RE.findall(result.stderr)]
    row["rounds"] = max(rounds) if rounds else ""
    return row


def write_registration_config(path: Path, gate: float, resolution: float,
                              max_points_per_voxel: int, log_level: str) -> None:
    path.write_text(json.dumps({
        "log_level": log_level,
        "map": {"resolution": resolution, "max_points_per_voxel": max_points_per_voxel},
        "registration": {"max_correspondence_distance": gate, "num_threads": 1},
    }, indent=2))


def write_hint(path: Path, recording: Path, x: float, y: float, yaw: float) -> None:
    """Poses file: key = input file name, value = [x y z roll pitch yaw]."""
    path.write_text(json.dumps({recording.name: [x, y, 0.0, 0.0, 0.0, yaw]}))


# ----------------------------------------------------------------------------
# sweep


def sweep_cases(args: argparse.Namespace) -> list[tuple[float, float, float, float, float]]:
    """(gate, resolution, position error, its direction, heading error) of every run of the grid."""
    cases = []
    for gate in args.gates:
        for resolution in args.resolutions:
            directions = args.directions_fine if resolution <= args.fine_resolution \
                else args.directions_coarse
            step = 360.0 / directions
            for position in args.positions:
                angles = [0.0] if position == 0 else [i * step for i in range(directions)]
                for angle in angles:
                    for heading in args.headings:
                        cases.append((gate, resolution, position, angle, heading))
    return cases


def cases_in(path: Path) -> set:
    """The cases a sweep CSV already holds."""
    with path.open() as handle:
        return {(float(row["gate_m"]), float(row["resolution_m"]),
                 float(row["hint_position_m"]), float(row["hint_direction_deg"]),
                 float(row["hint_heading_deg"])) for row in csv.DictReader(handle)}


def sweep(args: argparse.Namespace) -> int:
    work = Path(args.workdir)
    (work / "runs").mkdir(parents=True, exist_ok=True)
    min_distance = (args.min_distance if args.min_distance is not None
                    else min_distance_of(Path(args.mapping_config)))
    out = Path(args.out)
    done = cases_in(out) if args.resume and out.exists() else set()
    cases = [c for c in sweep_cases(args) if c not in done]
    print(f"{len(cases)} runs, {args.jobs} jobs, min_distance {min_distance}", flush=True)

    configs: dict = {}
    for gate in args.gates:
        for resolution in args.resolutions:
            path = work / f"cfg_g{gate}_r{resolution}.jsonc"
            write_registration_config(path, gate, resolution, args.max_points_per_voxel,
                                      "debug" if args.rounds else "info")
            configs[(gate, resolution)] = path

    lock = threading.Lock()
    mode = "a" if args.resume and out.exists() else "w"
    handle = out.open(mode, newline="")
    writer = csv.DictWriter(handle, fieldnames=FIELDS)
    if mode == "w":
        writer.writeheader()
    recording = Path(args.recording)
    counter = [0]
    started = time.monotonic()

    def work_item(index_case):
        index, (gate, resolution, position, angle, heading) = index_case
        hint = work / "runs" / f"hint_{index}.jsonc"
        x = position * math.cos(math.radians(angle))
        y = position * math.sin(math.radians(angle))
        write_hint(hint, recording, x, y, math.radians(heading))
        row = run_registration(Path(args.binary), configs[(gate, resolution)], hint,
                               Path(args.map), recording, args.first_scans, min_distance)
        hint.unlink(missing_ok=True)
        radius = math.ceil(gate / resolution * (1.0 - 1e-6))
        row.update(gate_m=gate, resolution_m=resolution,
                   radius_voxels=min(max(radius, 1), MAX_SEARCH_RADIUS),
                   radius_clamped=int(radius > MAX_SEARCH_RADIUS),
                   hint_position_m=position, hint_direction_deg=angle,
                   hint_heading_deg=heading)
        if "x" in row:
            row["position_error_m"] = round(math.sqrt(row["x"] ** 2 + row["y"] ** 2 + row["z"] ** 2), 6)
            row["rotation_error_deg"] = round(
                rotation_angle_deg(row["roll"], row["pitch"], row["yaw"]), 4)
            row["success"] = int(row["position_error_m"] <= args.max_position
                                 and row["rotation_error_deg"] <= args.max_rotation_deg)
        else:
            row["success"] = 0
            print(f"run failed: {row.get('error')}", file=sys.stderr)
        with lock:
            writer.writerow({k: row.get(k, "") for k in FIELDS})
            handle.flush()
            counter[0] += 1
            if counter[0] % 50 == 0:
                print(f"{counter[0]}/{len(cases)} after {time.monotonic() - started:.0f} s",
                      flush=True)

    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        list(pool.map(work_item, enumerate(cases)))
    handle.close()
    print(f"done in {time.monotonic() - started:.0f} s -> {out}")
    return 0


# ----------------------------------------------------------------------------
# summarize


def load_rows(path: Path) -> list[dict]:
    rows = []
    with path.open() as handle:
        for raw in csv.DictReader(handle):
            row = {}
            for key, value in raw.items():
                try:
                    row[key] = float(value) if value != "" else None
                except ValueError:
                    row[key] = value
            if row.get("matched_points") is not None and row.get("used_points"):
                # The program prints a rounded percentage; the CSV may hold that.
                row["matched_fraction"] = row["matched_points"] / row["used_points"]
            rows.append(row)
    return rows


def summarize(args: argparse.Namespace) -> int:
    rows = load_rows(Path(args.csv))
    groups: dict = defaultdict(list)
    for row in rows:
        groups[(row["gate_m"], row["resolution_m"])].append(row)
    print(f"{len(rows)} runs; success = within {args.max_position} m and "
          f"{args.max_rotation_deg} deg of the identity\n")
    for (gate, resolution), group in sorted(groups.items()):
        positions = sorted({r["hint_position_m"] for r in group})
        headings = sorted({r["hint_heading_deg"] for r in group})
        clamped = group[0]["radius_clamped"]
        print(f"### gate {gate:g} m, resolution {resolution:g} m "
              f"(search radius {int(group[0]['radius_voxels'])} voxels"
              f"{', CLAMPED' if clamped else ''}), successes / runs\n")
        print("| position error (m) \\ heading error (deg) | "
              + " | ".join(f"{h:g}" for h in headings) + " |")
        print("|---|" + "---|" * len(headings))
        for position in positions:
            cells = []
            for heading in headings:
                cell = [r for r in group if r["hint_position_m"] == position
                        and r["hint_heading_deg"] == heading]
                cells.append(f"{int(sum(r['success'] or 0 for r in cell))}/{len(cell)}")
            print(f"| {position:g} | " + " | ".join(cells) + " |")
        seconds = [r["seconds"] for r in group if r["seconds"] is not None]
        rounds = [r["rounds"] for r in group if r["rounds"] is not None]
        line = (f"\nwall time per run: median {statistics.median(seconds):.2f} s, "
                f"max {max(seconds):.2f} s")
        if rounds:
            line += f"; rounds median {statistics.median(rounds):g}, max {max(rounds):g}"
        print(line)
        successes = [r for r in group if r["success"]]
        wrong = [r for r in group if not r["success"] and r["matched_fraction"] is not None]
        if successes and wrong:
            worst_matched = min(r["matched_fraction"] for r in successes)
            worst_rms = max(r["rms_m"] for r in successes)
            median_rms = statistics.median(r["rms_m"] for r in successes)
            both = [r for r in wrong if r["matched_fraction"] >= worst_matched
                    and r["rms_m"] <= worst_rms]
            either = [r for r in wrong if r["matched_fraction"] >= worst_matched
                      or r["rms_m"] <= worst_rms]
            print(f"successes: matched >= {100 * worst_matched:.1f} %, RMS "
                  f"{1e3 * min(r['rms_m'] for r in successes):.1f} / "
                  f"{1e3 * median_rms:.1f} / {1e3 * worst_rms:.1f} mm (min / median / max)")
            print(f"converged-wrong runs: {len(wrong)}; matched >= the worst success AND "
                  f"RMS <= its RMS: {len(both)}; either of the two: {len(either)}")
            for r in sorted(either, key=lambda r: r["rms_m"])[:args.list_wrong]:
                print(f"  wrong: hint {r['hint_position_m']:g} m @ {r['hint_direction_deg']:g} deg, "
                      f"{r['hint_heading_deg']:g} deg heading -> error "
                      f"{r['position_error_m']:.3f} m / {r['rotation_error_deg']:.2f} deg, "
                      f"matched {100 * r['matched_fraction']:.2f} %, RMS {1e3 * r['rms_m']:.1f} mm")
        elif wrong:
            print("no successful run in this configuration")
        print()
    return 0


# ----------------------------------------------------------------------------
# overlap


def overlap(args: argparse.Namespace) -> int:
    work = Path(args.workdir)
    work.mkdir(parents=True, exist_ok=True)
    min_distance = (args.min_distance if args.min_distance is not None
                    else min_distance_of(Path(args.mapping_config)))
    config = work / f"cfg_overlap_g{args.gate}_r{args.resolution}.jsonc"
    write_registration_config(config, args.gate, args.resolution,
                              args.max_points_per_voxel, "info")
    headings = [i * args.heading_step for i in range(int(round(360 / args.heading_step)))]
    steps = int(round(args.lattice / args.lattice_step)) if args.lattice > 0 else 0
    offsets = [i * args.lattice_step for i in range(-steps, steps + 1)]
    starts = [(x, y) for x in offsets for y in offsets]

    tasks = []
    for pair in args.pairs:
        map_ply, recording = (Path(p) for p in pair.split(":"))
        for x, y in starts:
            for heading in headings:
                tasks.append((map_ply, recording, x, y, heading))
    print(f"{len(tasks)} runs", flush=True)

    def run_task(item):
        index, (map_ply, recording, x, y, heading) = item
        hint = work / f"hint_overlap_{index}.jsonc"
        write_hint(hint, recording, x, y, math.radians(heading))
        row = run_registration(Path(args.binary), config, hint, map_ply, recording,
                               args.first_scans, min_distance)
        hint.unlink(missing_ok=True)
        row.update(map=map_ply.name, recording=recording.name, hint_x_m=x, hint_y_m=y,
                   hint_heading_deg=heading)
        return row

    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        rows = list(pool.map(run_task, enumerate(tasks)))

    for pair in args.pairs:
        map_ply, recording = (Path(p) for p in pair.split(":"))
        mine = [r for r in rows if r["recording"] == recording.name
                and r["map"] == map_ply.name and "matched_fraction" in r]
        if not mine:
            print(f"{recording.name} in {map_ply.name}: no run produced a result")
            continue
        best = min(mine, key=lambda r: (r["rms_m"], -r["matched_fraction"]))
        print(f"{recording.name} in {map_ply.name}: lowest RMS {1e3 * best['rms_m']:.1f} mm "
              f"(matched {100 * best['matched_fraction']:.1f} %) from hint "
              f"({best['hint_x_m']:g}, {best['hint_y_m']:g}) m, "
              f"{best['hint_heading_deg']:g} deg, pose "
              f"[{best['x']:.3f} {best['y']:.3f} {best['z']:.3f} {best['roll']:.3f} "
              f"{best['pitch']:.3f} {best['yaw']:.3f}]; runs with RMS < "
              f"{1e3 * args.good_rms:g} mm: "
              f"{sum(r['rms_m'] < args.good_rms for r in mine)}/{len(mine)}")
        if len(mine) <= len(headings):
            print("  matched % by hint heading: "
                  + " ".join(f"{100 * r['matched_fraction']:.1f}" for r in mine))
    if args.out:
        keys = ["map", "recording", "hint_x_m", "hint_y_m", "hint_heading_deg", "exit_code",
                "used_points", "matched_points", "matched_fraction", "rms_m",
                "x", "y", "z", "roll", "pitch", "yaw", "seconds"]
        with Path(args.out).open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=keys, extrasaction="ignore")
            writer.writeheader()
            writer.writerows(rows)
    return 0


# ----------------------------------------------------------------------------


def floats(text: str) -> list[float]:
    return [float(v) for v in text.split(",")]


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)

    def common(p: argparse.ArgumentParser) -> None:
        p.add_argument("--binary", default=str(REPO / "build/gcc/register_scans"))
        p.add_argument("--workdir", default=str(REPO / "build/localization_probe"))
        p.add_argument("--first-scans", type=int, default=10)
        p.add_argument("--mapping-config",
                       default=str(REPO / "test/integration/mslam_pose_graph.jsonc"),
                       help="mslam config whose min_distance_to_center is passed on")
        p.add_argument("--min-distance", type=float, default=None,
                       help="override min_distance_to_center (m)")
        p.add_argument("--max-points-per-voxel", type=int, default=8,
                       help="map.max_points_per_voxel of the registration config")

    p = sub.add_parser("sweep", help="gate x resolution x hint error grid")
    common(p)
    p.add_argument("--map", required=True, help="map PLY (bench_slam --save-map)")
    p.add_argument("--recording", default=str(REPO / "test/data/living_room_garden.pbscan"))
    p.add_argument("--out", default=str(REPO / "build/localization_probe/sweep.csv"))
    p.add_argument("--gates", type=floats, default=[0.3, 0.5, 1.0])
    p.add_argument("--resolutions", type=floats, default=[0.1, 0.25, 0.5])
    p.add_argument("--positions", type=floats, default=[0, 0.1, 0.25, 0.5, 1, 2],
                   help="hint position error (m), in the horizontal plane")
    p.add_argument("--headings", type=floats, default=[0, 5, 15, 30, 60, 90, 180],
                   help="hint heading error (deg), about z")
    p.add_argument("--directions-fine", type=int, default=8,
                   help="position directions at resolutions <= --fine-resolution")
    p.add_argument("--directions-coarse", type=int, default=4)
    p.add_argument("--fine-resolution", type=float, default=0.1)
    p.add_argument("--max-position", type=float, default=0.02, help="success bound (m)")
    p.add_argument("--max-rotation-deg", type=float, default=0.5, help="success bound (deg)")
    p.add_argument("--jobs", type=int, default=8, help="parallel register_scans processes")
    p.add_argument("--no-rounds", dest="rounds", action="store_false",
                   help="log at info instead of debug (the rounds column is then empty)")
    p.add_argument("--resume", action="store_true", help="append to --out, skipping done runs")
    p.set_defaults(func=sweep)

    p = sub.add_parser("summarize", help="markdown tables from a sweep CSV")
    p.add_argument("csv")
    p.add_argument("--max-position", type=float, default=0.02)
    p.add_argument("--max-rotation-deg", type=float, default=0.5)
    p.add_argument("--list-wrong", type=int, default=8,
                   help="how many look-alike converged-wrong runs to list per configuration")
    p.set_defaults(func=summarize)

    p = sub.add_parser("overlap", help="first scans of other recordings against a map")
    common(p)
    p.add_argument("pairs", nargs="+", metavar="MAP.ply:RECORDING.pbscan")
    p.add_argument("--gate", type=float, default=1.0)
    p.add_argument("--resolution", type=float, default=0.25)
    p.add_argument("--heading-step", type=float, default=45.0)
    p.add_argument("--lattice", type=float, default=0.0,
                   help="also start from a square lattice of positions within this "
                        "half-extent (m) around the identity; 0 = the identity only")
    p.add_argument("--lattice-step", type=float, default=1.0)
    p.add_argument("--good-rms", type=float, default=0.025,
                   help="RMS (m) counted as a good fit in the summary line")
    p.add_argument("--jobs", type=int, default=8)
    p.add_argument("--out", default=None, help="CSV of every run")
    p.set_defaults(func=overlap)

    args = parser.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
