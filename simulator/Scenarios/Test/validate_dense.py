"""
validate_dense.py -- detect ghost buckets in route_dense.json.

A "ghost bucket" is a cluster of dense samples that all share (nearly)
the same global_arc but are physically spread out by >5 m. They are
the on-disk fingerprint of the densifier walking past the chord
endpoint or down a wrong branch at a junction -- every sample whose
chord_arc projection got clamped to chord_len lands in the same arc
bin, but their x/y positions can be tens of metres apart. The
handler's binary search then linearly interpolates BETWEEN those
positions and aims the controller into nothing.

This script stays in the repo as a regression detector. Re-run it
after any change to Test/densify_route.py, after regenerating
route_dense.json, or whenever PVHA_04 starts misbehaving in ways
that hint at lane-geometry issues.

Run from the Scenarios/ directory:

    python Test/validate_dense.py
    python Test/validate_dense.py --quadrant PVHA
    python Test/validate_dense.py --max-span-m 3.0  # tighter threshold

Exit codes:
    0  -- file looks clean
    1  -- one or more ghost buckets detected (details printed)
    2  -- file missing or unreadable
"""

import argparse
import json
import sys
from pathlib import Path


THIS_DIR = Path(__file__).resolve().parent
SCENARIOS_DIR = THIS_DIR.parent


def parse_args():
    p = argparse.ArgumentParser(
        description="Detect ghost-bucket clusters AND rogue-sample "
                    "forward-vector flips in route_dense.json.")
    p.add_argument("--quadrant", default="PVHA",
                   help="Quadrant folder name (default PVHA).")
    p.add_argument("--bucket-resolution-m", type=float, default=0.1,
                   help="Round global_arc to this resolution before "
                        "grouping samples (default 0.1 m).")
    p.add_argument("--min-samples", type=int, default=6,
                   help="A bucket needs at least this many samples "
                        "to be considered (default 6).")
    p.add_argument("--max-span-m", type=float, default=5.0,
                   help="If x_span + y_span exceeds this within a "
                        "bucket, the bucket is a ghost (default 5.0).")
    p.add_argument("--rogue-fwd-cos-threshold", type=float, default=0.5,
                   help="Consecutive samples whose forward-vector dot "
                        "product is below this (i.e. >60 deg change "
                        "frame-to-frame) are flagged as rogue. "
                        "Default 0.5.")
    return p.parse_args()


def main():
    args = parse_args()
    path = SCENARIOS_DIR / args.quadrant / "route_dense.json"
    if not path.is_file():
        print(f"FAIL: {path} not found. Run "
              f"`python Test/densify_route.py --quadrant {args.quadrant}` "
              f"first.")
        sys.exit(2)

    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
    except Exception as e:
        print(f"FAIL: could not read {path}: {e}")
        sys.exit(2)

    samples = data.get("samples") or []
    if not samples:
        print(f"FAIL: {path} has no samples.")
        sys.exit(2)

    # ---- Check 1: ghost buckets ----------------------------------
    # Cluster of samples sharing the same global_arc but spread out
    # physically -- symptom of the densifier walking past the chord
    # endpoint or down a wrong branch.
    buckets = {}
    for s in samples:
        key = round(s["global_arc"] / args.bucket_resolution_m)
        buckets.setdefault(key, []).append(s)

    bad_buckets = []
    for key, group in sorted(buckets.items()):
        if len(group) < args.min_samples:
            continue
        xs = [s["x"] for s in group]
        ys = [s["y"] for s in group]
        x_span = max(xs) - min(xs)
        y_span = max(ys) - min(ys)
        if x_span + y_span > args.max_span_m:
            arc = key * args.bucket_resolution_m
            bad_buckets.append((arc, len(group), x_span, y_span))

    # ---- Check 2: rogue-fwd samples ------------------------------
    # CARLA's lane graph at junctions sometimes returns a waypoint
    # whose forward vector points down the CROSSING lane rather than
    # the main road. If such a sample landed in the file, the next
    # sample (on the real road) will disagree with it by 90-180 deg.
    # Flag any consecutive pair whose forward dot product < threshold.
    rogue_pairs = []
    for i in range(len(samples) - 1):
        a = samples[i]
        b = samples[i + 1]
        dot = a["fwd_x"] * b["fwd_x"] + a["fwd_y"] * b["fwd_y"]
        if dot < args.rogue_fwd_cos_threshold:
            rogue_pairs.append((a["global_arc"], b["global_arc"], dot))

    # ---- Report --------------------------------------------------
    ok_buckets = not bad_buckets
    ok_rogue = not rogue_pairs
    if ok_buckets and ok_rogue:
        print(f"OK: no ghost buckets found in route_dense.json "
              f"({len(samples)} samples, {len(buckets)} buckets at "
              f"{args.bucket_resolution_m} m resolution, threshold "
              f"x+y span > {args.max_span_m} m with >= "
              f"{args.min_samples} samples).")
        print(f"OK: no rogue-fwd pairs (all consecutive samples have "
              f"forward dot product >= {args.rogue_fwd_cos_threshold}, "
              f"i.e. <60 deg change frame-to-frame).")
        sys.exit(0)

    if not ok_buckets:
        print(f"FAIL: {len(bad_buckets)} ghost bucket(s) in "
              f"route_dense.json (threshold x+y span > "
              f"{args.max_span_m} m with >= {args.min_samples} "
              f"samples, resolution {args.bucket_resolution_m} m):")
        header = (f"{'global_arc':>12}  {'n_samples':>9}  "
                  f"{'x_span':>8}  {'y_span':>8}")
        print(header)
        print("-" * len(header))
        for arc, n, xs, ys in bad_buckets:
            print(f"{arc:>12.2f}  {n:>9}  {xs:>8.2f}  {ys:>8.2f}")
        print()

    if not ok_rogue:
        print(f"FAIL: {len(rogue_pairs)} rogue-fwd pair(s) in "
              f"route_dense.json (consecutive samples with forward "
              f"dot product < {args.rogue_fwd_cos_threshold}, i.e. "
              f">60 deg change frame-to-frame -- typical signature "
              f"of CARLA junction waypoints whose transform belongs "
              f"to the crossing lane):")
        header = f"{'arc_a':>10}  {'arc_b':>10}  {'fwd_dot':>8}"
        print(header)
        print("-" * len(header))
        for a, b, dot in rogue_pairs:
            print(f"{a:>10.2f}  {b:>10.2f}  {dot:>8.3f}")

    sys.exit(1)


if __name__ == "__main__":
    main()
