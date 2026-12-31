# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "scipy"]
# ///
"""Crispness of dense clouds (dense_cloud output), compared at the same places.

Run it with uv from the repo root, on a host with numpy and scipy (the dev
container has neither):

    uv run test/plane_thickness.py a.ply b.ply [...] [--radius 0.1]
        [--samples 20000] [--seed 0]

Query positions are a fixed random sample of the FIRST cloud. At each query,
each cloud's neighbours within the radius (at most 400, a fixed random subset)
get a PCA plane; thickness = sqrt(smallest eigenvalue), the spread along the
normal. A query counts only if it is planar (smallest eigenvalue < 0.1 x the
middle one, at least 20 neighbours) in EVERY cloud, so all clouds are judged on
the same patches. Prints, per cloud, the median / mean / p90 thickness over
those patches and the median per-patch ratio to the first cloud.

A thinner plane means sharper surfaces: use it to compare the same recording
built with different trajectories or deskew modes (see readme.md, "Dense point
cloud from a trajectory"). Needs binary little-endian PLYs whose properties
are all float32, x y z first, as dense_cloud and bench_slam --save-map write
them.
"""
import argparse
import sys

import numpy as np
from scipy.spatial import cKDTree


def read_ply(path):
    with open(path, "rb") as f:
        count = None
        props = []
        while True:
            tokens = f.readline().decode("latin-1").split()
            if tokens[:2] == ["element", "vertex"]:
                count = int(tokens[2])
            elif tokens and tokens[0] == "property":
                props.append(tokens[-1])
            elif tokens == ["end_header"]:
                break
        data = np.fromfile(f, dtype="<f4", count=len(props) * count).reshape(-1, len(props))
    return data[:, :3].astype(np.float64)


def thickness(points, queries, radius, rng):
    tree = cKDTree(points)
    neighbours = tree.query_ball_point(queries, r=radius, workers=-1)
    out = np.full(len(queries), np.nan)
    for q, idx in enumerate(neighbours):
        if len(idx) < 20:
            continue
        if len(idx) > 400:
            idx = rng.choice(idx, size=400, replace=False)
        p = points[idx]
        w = np.linalg.eigvalsh(np.cov((p - p.mean(0)).T))
        if w[0] < 0.1 * w[1]:
            out[q] = np.sqrt(max(w[0], 0.0))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("clouds", nargs="+", metavar="cloud.ply",
                        help="PLY clouds; the first one picks the query points")
    parser.add_argument("--radius", type=float, default=0.1,
                        help="neighbourhood radius in m (default 0.1)")
    parser.add_argument("--samples", type=int, default=20000,
                        help="query points sampled from the first cloud (default 20000)")
    parser.add_argument("--seed", type=int, default=0,
                        help="seed of the query sample (the neighbour subsets use seed + 1)")
    args = parser.parse_args()

    clouds = [read_ply(p) for p in args.clouds]
    rng = np.random.default_rng(args.seed)
    first = clouds[0]
    queries = first[rng.choice(len(first), size=min(args.samples, len(first)), replace=False)]
    results = [thickness(c, queries, args.radius, np.random.default_rng(args.seed + 1)) for c in clouds]
    common = np.all([~np.isnan(r) for r in results], axis=0)
    print(f"r={args.radius} m, {args.samples} queries, planar in every cloud: {common.sum()}")
    if not common.any():
        print("no patch is planar in every cloud", file=sys.stderr)
        return 1
    base = results[0][common]
    for path, pts, r in zip(args.clouds, clouds, results):
        t = r[common]
        print(f"  {path.split('/')[-1]:<28} {len(pts):>9} pts  thickness mm median {1e3*np.median(t):6.2f}"
              f"  mean {1e3*t.mean():6.2f}  p90 {1e3*np.quantile(t, 0.9):6.2f}"
              f"  | median ratio to first {np.median(t / base):.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
