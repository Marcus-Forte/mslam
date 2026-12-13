#!/usr/bin/env python3
"""Hint-error grids of the localization start's InitialAligner (Step 0b).

Drives `bench_align --grid` (stdlib only, so it runs in the dev container):

  run     one variant (a set of `--set init_xxx=value` overrides and a fine-map
          radius) on some recording pairs and search windows; one CSV per
          (variant, window, pair) under --out. The reference pose of a positive
          pair is what the aligner accepts from the identity with the narrow
          hint (cached in <out>/references.json); the self pair's is the
          identity.
  report  markdown tables from the CSVs of a variant: success per hint error,
          the false accepts, the gate separation, the times.

The pairs are the first `init_scans` scans of a recording against the
pose-graph map (`bench_slam mslam_pose_graph.jsonc --save-map`) of another:

  positive   full-house-fast in full-house, living-room-v2 in full-house,
             full-house in living-room-v2, full-house-fast in living-room-v2
  self       living_room_garden in its own map (the optimistic bound)
  negative   living_room_garden in full-house and in living-room-v2,
             full-house in living_room_garden: any acceptance is a false accept

There is no ground truth for the real pairs: success means within 2 cm and
0.5 deg of the reference. Windows: `a` is the default hint window (0.5 m,
0.26 rad), `b` the wide one (1.5 m, a full heading sweep).

Example (repository root, inside the container)::

  python3 test/localization_align.py run --variant base --windows a b --jobs 8
  python3 test/localization_align.py report --variant base
"""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import json
import math
import re
import shlex
import statistics
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
PROBE = REPO / "build" / "localization_probe"
DEFAULT_OUT = PROBE / "0b"
BINARY = REPO / "build" / "gcc" / "test" / "bench_align"
CONFIG = REPO / "test" / "integration" / "mslam_pose_graph.jsonc"
MAPS = {
    "full-house": PROBE / "full-house_pg.ply",
    "living-room-v2": PROBE / "living-room-v2_pg.ply",
    "living_room_garden": PROBE / "lrg_pg.ply",
}
RECORDINGS = REPO / "test" / "data"
SIM = REPO / "simulator" / "out" / "localization"
MAPS["two_rooms_loop"] = SIM / "loop_pg.ply"

# name: (recording, map, class)
PAIRS = {
    "fhf_in_fh": ("full-house-fast", "full-house", "positive"),
    "lrv2_in_fh": ("living-room-v2", "full-house", "positive"),
    "fh_in_lrv2": ("full-house", "living-room-v2", "positive"),
    "fhf_in_lrv2": ("full-house-fast", "living-room-v2", "positive"),
    "lrg_self": ("living_room_garden", "living_room_garden", "self"),
    "lrg_in_fh": ("living_room_garden", "full-house", "negative"),
    "lrg_in_lrv2": ("living_room_garden", "living-room-v2", "negative"),
    "fh_in_lrg": ("full-house", "living_room_garden", "negative"),
    # Simulator (noise-free, measured scan pattern): the loop's own first scans
    # in its map, and the start of the relocalize trajectory.
    "sim_self": ("two_rooms_loop", "two_rooms_loop", "self"),
    "sim_reloc": ("two_rooms_relocalize", "two_rooms_loop", "truth"),
}
# Truth of sim_reloc's start in the map frame (the loop run's start pose):
# T_world_loopstart^-1 * T_world_start2 from the two gt-logs = (1.5, -1.5, 0),
# heading 75 deg, level. Euler Rx Ry Rz.
TRUTH = {"sim_reloc": [1.5, -1.5, 0.0, 0.0, 0.0, 1.3089969389957472]}
REAL = [name for name in PAIRS if not name.startswith("sim_")]
WINDOWS = {"a": (0.5, 0.26), "b": (1.5, 3.1416)}
SUCCESS_POSITION_M = 0.02
SUCCESS_ROTATION_DEG = 0.5

FIELDS = ["pair", "class", "window", "variant", "position_m", "direction_deg",
          "heading_deg", "accepted", "reason", "position_error_m",
          "rotation_error_deg", "matched_fraction", "matched", "rms_m",
          "uniqueness", "translation_information", "rotation_information",
          "candidates", "refinements", "distinct", "total_ms"]


def heading_of(roll: float, pitch: float, yaw: float) -> float:
    """Heading atan2(R10, R00) of R = Rx(roll) Ry(pitch) Rz(yaw)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return math.atan2(cr * sy + sr * sp * cy, cp * cy)


def bench(args_list: list[str], pair: str, extra: list[str] | None = None,
          threads: int = 1) -> subprocess.CompletedProcess:
    recording, map_name, _ = PAIRS[pair]
    path = (SIM / f"{recording}.pbscan" if pair.startswith("sim_")
            else RECORDINGS / f"{recording}.pbscan")
    command = [str(BINARY), "-c", str(CONFIG), "--map", str(MAPS[map_name]),
               "--threads", str(threads)] + (extra or []) + args_list + [
                   str(path)]
    return subprocess.run(command, capture_output=True, text=True, check=False)


def reference_of(pair: str, out: Path) -> dict | None:
    """The reference pose of a pair (None for a negative pair)."""
    kind = PAIRS[pair][2]
    if kind == "negative":
        return None
    if kind == "self":
        return {"pose": [0.0] * 6, "source": "identity"}
    if kind == "truth":
        return {"pose": TRUTH[pair], "source": "simulator ground truth"}
    cache = out / "references.json"
    known = json.loads(cache.read_text()) if cache.exists() else {}
    if pair in known:
        return known[pair]
    result = bench(["--hint", "0,0,0,0"], pair)
    text = result.stdout
    reason = re.search(r"^reason: (\S+)", text, re.M)
    pose = re.search(r"^pose: (.*)$", text, re.M)
    if not reason or reason.group(1) != "accepted" or not pose:
        raise SystemExit(f"{pair}: no reference, the identity hint gave "
                         f"{reason.group(1) if reason else 'no output'}")
    values = [float(v) for v in pose.group(1).split()]
    known[pair] = {"pose": values, "source": "accepted from the identity"}
    cache.write_text(json.dumps(known, indent=1))
    return known[pair]


def run_job(pair: str, window: str, variant: str, out: Path, sets: list[str],
            fine_radius: int | None, positions: str, directions: str,
            headings: str, threads: int, passthrough: list[str]) -> tuple[str, str, int, float]:
    reference = reference_of(pair, out)
    sigma_position, sigma_heading = WINDOWS[window]
    args = ["--grid", "--label", pair, "--position-sigma", str(sigma_position),
            "--heading-sigma", str(sigma_heading), "--grid-positions",
            positions, "--grid-directions", directions, "--grid-headings",
            headings]
    if reference:
        pose = reference["pose"]
        center = f"{pose[0]},{pose[1]},{pose[2]},{heading_of(*pose[3:]):.9f}"
        args += ["--reference", ",".join(f"{v:.9f}" for v in pose),
                 "--center", center]
    else:
        args += ["--center", "0,0,0,0"]
    extra: list[str] = list(passthrough)
    for item in sets:
        extra += ["--set", item]
    if fine_radius is not None:
        extra += ["--fine-radius", str(fine_radius)]
    result = bench(args, pair, extra, threads)
    rows = [line for line in result.stdout.splitlines()
            if line.startswith("GRID,") and not line.startswith("GRID,label")]
    path = out / f"{variant}_{window}_{pair}.csv"
    with path.open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(FIELDS)
        for line in rows:
            cells = line.split(",")[1:]
            writer.writerow([cells[0], PAIRS[pair][2], window, variant]
                            + cells[1:])
    seconds = sum(float(r.split(",")[-1]) for r in rows) / 1000.0
    return pair, window, len(rows), seconds


def run(args: argparse.Namespace) -> int:
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    pairs = args.pairs or REAL
    # References first, one at a time (they are cached).
    for pair in pairs:
        reference_of(pair, out)
    jobs = [(pair, window) for window in args.windows for pair in pairs]
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        futures = [pool.submit(run_job, pair, window, args.variant, out,
                               args.set, args.fine_radius, args.positions,
                               args.directions, args.headings, args.threads,
                               shlex.split(" ".join(args.extra)))
                   for pair, window in jobs]
        for future in concurrent.futures.as_completed(futures):
            pair, window, count, seconds = future.result()
            print(f"{args.variant} {window} {pair}: {count} runs, "
                  f"{seconds:.0f} s of alignments", flush=True)
    return 0


# --- report -----------------------------------------------------------------

def to_float(text: str) -> float | None:
    return float(text) if text not in ("", None) else None


def load(out: Path, variant: str, windows: list[str] | None = None) -> list[dict]:
    rows: list[dict] = []
    for path in sorted(out.glob(f"{variant}_*_*.csv")):
        stem = path.stem[len(variant) + 1:]
        window = stem.split("_", 1)[0]
        if not re.fullmatch(r"[ab]", window) or (windows and window not in windows):
            continue
        with path.open() as handle:
            for row in csv.DictReader(handle):
                for key in ["position_m", "direction_deg", "heading_deg",
                            "matched_fraction", "rms_m", "uniqueness",
                            "translation_information", "rotation_information",
                            "total_ms", "candidates", "refinements",
                            "distinct", "matched"]:
                    row[key] = float(row[key])
                row["accepted"] = row["accepted"] == "1"
                row["position_error_m"] = to_float(row["position_error_m"])
                row["rotation_error_deg"] = to_float(row["rotation_error_deg"])
                row["correct"] = (
                    row["position_error_m"] is not None
                    and row["position_error_m"] <= SUCCESS_POSITION_M
                    and row["rotation_error_deg"] <= SUCCESS_ROTATION_DEG)
                row["false_accept"] = row["accepted"] and not row["correct"]
                row["has_pose"] = row["matched"] > 0
                rows.append(row)
    return rows


def rate(rows: list[dict], key: str = "correct") -> str:
    if not rows:
        return "-"
    return f"{sum(1 for r in rows if r[key])}/{len(rows)}"


def table_success(rows: list[dict], title: str) -> list[str]:
    lines = [f"**{title}**", ""]
    headings = sorted({r["heading_deg"] for r in rows})
    positions = sorted({r["position_m"] for r in rows})
    lines.append("| position error | " + " | ".join(
        f"{h:g} deg" for h in headings) + " | all |")
    lines.append("| --- |" + " --- |" * (len(headings) + 1))
    for p in positions:
        cells = [rate([r for r in rows if r["position_m"] == p
                       and r["heading_deg"] == h]) for h in headings]
        lines.append(f"| {p:g} m | " + " | ".join(cells) + " | "
                     + rate([r for r in rows if r["position_m"] == p]) + " |")
    lines.append("| all | " + " | ".join(
        rate([r for r in rows if r["heading_deg"] == h]) for h in headings)
        + f" | {rate(rows)} |")
    return lines + [""]


def report(args: argparse.Namespace) -> int:
    out = Path(args.out)
    rows = load(out, args.variant, args.windows)
    if not rows:
        raise SystemExit("no rows")
    lines: list[str] = []
    for window in sorted({r["window"] for r in rows}):
        w = [r for r in rows if r["window"] == window]
        for kind in ("positive", "self", "truth"):
            k = [r for r in w if r["class"] == kind]
            if k:
                lines += table_success(
                    k, f"variant {args.variant}, window {window}, {kind} "
                       f"pairs: correct (within 2 cm and 0.5 deg of the "
                       f"reference), of all runs")
        neg = [r for r in w if r["class"] == "negative"]
        pos = [r for r in w if r["class"] in ("positive", "self", "truth")]
        lines.append(f"Window {window}: accepted and correct "
                     f"{rate(pos)}; accepted at all in positive/self "
                     f"{rate(pos, 'accepted')}; false accepts in positive/self "
                     f"{rate(pos, 'false_accept')}; accepted in negative "
                     f"{rate(neg, 'accepted')}.")
        lines.append("")
        lines.append("| pair | runs | accepted | correct | false accepts | "
                     "median ms | max ms |")
        lines.append("| --- | --- | --- | --- | --- | --- | --- |")
        for pair in PAIRS:
            p = [r for r in w if r["pair"] == pair]
            if not p:
                continue
            times = [r["total_ms"] for r in p]
            lines.append(f"| {pair} | {len(p)} | {rate(p, 'accepted')} | "
                         f"{rate(p)} | {rate(p, 'false_accept')} | "
                         f"{statistics.median(times):.0f} | {max(times):.0f} |")
        lines.append("")
    print("\n".join(lines))
    return 0


def gates(args: argparse.Namespace) -> int:
    """Correct against wrong results, per gate quantity."""
    out = Path(args.out)
    rows = [r for r in load(out, args.variant, args.windows) if r["has_pose"]]
    correct = [r for r in rows if r["correct"]]
    wrong = [r for r in rows if not r["correct"]]
    print(f"{len(correct)} correct and {len(wrong)} wrong results with a pose "
          f"(variant {args.variant}, windows {args.windows or 'all'})")

    def quantiles(values: list[float]) -> str:
        if not values:
            return "-"
        values = sorted(values)
        pick = lambda q: values[min(len(values) - 1, int(q * len(values)))]
        return (f"min {values[0]:.4g}, p5 {pick(.05):.4g}, median "
                f"{pick(.5):.4g}, p95 {pick(.95):.4g}, max {values[-1]:.4g}")

    for name, key, scale in [("rms (mm)", "rms_m", 1e3),
                             ("matched fraction", "matched_fraction", 1.0),
                             ("matched points", "matched", 1.0),
                             ("translation information",
                              "translation_information", 1.0),
                             ("rotation information", "rotation_information",
                              1.0)]:
        print(f"- {name}: correct: " + quantiles(
            [r[key] * scale for r in correct]))
        print(f"  {'':{len(name)}}  wrong:   " + quantiles(
            [r[key] * scale for r in wrong]))
    uniq = [r["uniqueness"] for r in correct if r["uniqueness"] >= 0]
    uniq_wrong = [r["uniqueness"] for r in wrong if r["uniqueness"] >= 0]
    print(f"- uniqueness (runner-up RMS / best RMS; runs with a runner-up): "
          f"correct ({len(uniq)} of {len(correct)}): {quantiles(uniq)}")
    print(f"  wrong ({len(uniq_wrong)} of {len(wrong)}): "
          f"{quantiles(uniq_wrong)}")
    print("- wrong results that pass every current gate "
          f"(= false accepts): {sum(1 for r in wrong if r['accepted'])}")
    # Per threshold: how many wrong are rejected / correct are lost.
    print("\nrms threshold (mm): wrong results below it / correct above it")
    for t in [10, 12, 15, 17, 20, 25, 30, 40, 50]:
        print(f"  {t:3d}: wrong below {sum(1 for r in wrong if r['rms_m'] * 1e3 <= t):4d}"
              f" of {len(wrong)}, correct above "
              f"{sum(1 for r in correct if r['rms_m'] * 1e3 > t):4d} of {len(correct)}")
    print("\nmatched fraction threshold: wrong results at or above it / "
          "correct below it")
    for t in [0.5, 0.6, 0.7, 0.8, 0.9, 0.95, 0.98]:
        print(f"  {t:.2f}: wrong at/above "
              f"{sum(1 for r in wrong if r['matched_fraction'] >= t):4d}, "
              f"correct below "
              f"{sum(1 for r in correct if r['matched_fraction'] < t):4d}")
    return 0


def compare(args: argparse.Namespace) -> int:
    """One line per variant over the same subset of the grid."""
    out = Path(args.out)
    print(f"| variant | runs (pos+self+truth / neg) | correct | accepted wrong "
          f"(pos) | accepted (neg) | median ms | mean ms | max ms |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- |")
    for variant in args.variants:
        rows = load(out, variant, args.windows)
        if args.positions:
            rows = [r for r in rows if r["position_m"] in args.positions]
        if args.headings:
            rows = [r for r in rows if r["heading_deg"] in args.headings]
        if args.pairs:
            rows = [r for r in rows if r["pair"] in args.pairs]
        pos = [r for r in rows if r["class"] != "negative"]
        neg = [r for r in rows if r["class"] == "negative"]
        times = [r["total_ms"] for r in rows]
        print(f"| {variant} | {len(pos)} / {len(neg)} | {rate(pos)} | "
              f"{rate(pos, 'false_accept')} | {rate(neg, 'accepted')} | "
              f"{statistics.median(times):.0f} | {statistics.mean(times):.0f} | "
              f"{max(times):.0f} |")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawTextHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("run")
    p.add_argument("--variant", required=True)
    p.add_argument("--pairs", nargs="*", choices=list(PAIRS))
    p.add_argument("--windows", nargs="+", default=["a", "b"],
                   choices=list(WINDOWS))
    p.add_argument("--set", action="append", default=[],
                   help="init_xxx=value override (repeatable)")
    p.add_argument("--fine-radius", type=int)
    p.add_argument("--extra", action="append", default=[],
                   help='raw bench_align options, e.g. "--loss huber --loss-scale 0.03"')
    p.add_argument("--positions", default="0,0.25,0.5,1,2")
    p.add_argument("--directions", default="0,90,180,270")
    p.add_argument("--headings", default="0,15,30,60,90,180")
    p.add_argument("--jobs", type=int, default=8)
    p.add_argument("--threads", type=int, default=1)
    p.add_argument("--out", default=str(DEFAULT_OUT))
    p.set_defaults(func=run)

    p = sub.add_parser("compare")
    p.add_argument("--variants", nargs="+", required=True)
    p.add_argument("--windows", nargs="*", choices=list(WINDOWS))
    p.add_argument("--positions", nargs="*", type=float)
    p.add_argument("--headings", nargs="*", type=float)
    p.add_argument("--pairs", nargs="*", choices=list(PAIRS))
    p.add_argument("--out", default=str(DEFAULT_OUT))
    p.set_defaults(func=compare)

    for name, func in (("report", report), ("gates", gates)):
        p = sub.add_parser(name)
        p.add_argument("--variant", required=True)
        p.add_argument("--windows", nargs="*", choices=list(WINDOWS))
        p.add_argument("--out", default=str(DEFAULT_OUT))
        p.set_defaults(func=func)

    args = parser.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
