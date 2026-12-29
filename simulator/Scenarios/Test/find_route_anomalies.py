"""
find_route_anomalies.py — Flag suspicious points in a quadrant's route files.

Pure file analysis (no CARLA). Scans <quadrant>/route.json (raw marks) and
<quadrant>/route_dense.json (densified samples) for the kinds of defects that
make the playback "jump" — spurious detours/loops that double back and inflate
the arc length, big positional gaps, near-duplicate clusters, and (dense only)
forward-vector rogues / arc that doesn't advance.

For each file it prints the offending indices with position + arc, so you can
go delete them by hand. Dense anomalies also report their segment_idx, which
maps back to the raw waypoints [seg, seg+1] that produced them — so you can fix
the raw cause too.

Usage (from Scenarios/):
    python Test/find_route_anomalies.py --quadrant NVHA
    python Test/find_route_anomalies.py --quadrant NVHA --window 15 --spur-ratio 2.5
"""

import argparse
import json
import math
from pathlib import Path

THIS_DIR = Path(__file__).resolve().parent
SCENARIOS_DIR = THIS_DIR.parent

# Detection thresholds (overridable via CLI where useful).
REVERSAL_DEG = 150.0       # turn angle above which the path sharply doubles back
DUP_DIST_M = 0.10          # consecutive points closer than this == duplicate
GAP_FACTOR = 5.0           # gap if spacing > GAP_FACTOR * median spacing ...
GAP_ABS_M = 15.0           # ... and also bigger than this absolute distance
SPUR_WINDOW = 15           # points over which to measure out-and-back detours
SPUR_RATIO = 2.5           # arc/net-displacement above which it's a detour
SPUR_MIN_ARC_M = 20.0      # ignore tiny windows; only flag real detours
FWD_ROGUE_DOT = 0.5        # dense: consecutive forward vectors disagree below this
GHOST_ARC_EPS = 0.10       # dense: arc barely advances ...
GHOST_XY_M = 1.0           # ... while xy moves more than this == ghost/cluster


def dist(a, b):
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])


def cumulative_arc(pts):
    arc = [0.0] * len(pts)
    for i in range(1, len(pts)):
        arc[i] = arc[i - 1] + dist(pts[i - 1], pts[i])
    return arc


def median(xs):
    if not xs:
        return 0.0
    s = sorted(xs)
    n = len(s)
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def turn_angle_deg(a, b, c):
    """Interior turn angle at b for the path a->b->c (0 = straight,
    180 = full reversal)."""
    v1x, v1y = b["x"] - a["x"], b["y"] - a["y"]
    v2x, v2y = c["x"] - b["x"], c["y"] - b["y"]
    n1 = math.hypot(v1x, v1y)
    n2 = math.hypot(v2x, v2y)
    if n1 < 1e-6 or n2 < 1e-6:
        return 0.0
    cosang = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (n1 * n2)))
    return math.degrees(math.acos(cosang))


def contiguous_ranges(indices):
    """[3,4,5,9,10] -> [(3,5),(9,10)]."""
    out = []
    for i in sorted(indices):
        if out and i == out[-1][1] + 1:
            out[-1][1] = i
        else:
            out.append([i, i])
    return [(a, b) for a, b in out]


def find_spur_ranges(pts, arc, window, ratio, min_arc):
    """Index ranges where the path goes out and comes back (arc length far
    exceeds net displacement) — the detours that inflate 'metres left'."""
    flagged = set()
    n = len(pts)
    for i in range(n - window):
        arclen = arc[i + window] - arc[i]
        net = dist(pts[i], pts[i + window])
        if arclen >= min_arc and arclen / max(net, 0.1) >= ratio:
            flagged.update(range(i, i + window + 1))
    return contiguous_ranges(flagged)


def find_loops(pts, min_gap=25, dist_thr=4.0):
    """Self-proximity loops: where a point comes back within dist_thr of a much
    earlier point (index gap > min_gap). The clearest signature of the path
    doubling back on itself, independent of detour size. Returns clusters as
    dicts {i0,i1,jmin,jmax,dmin} meaning points [i0..i1] revisit [jmin..jmax]."""
    n = len(pts)
    clusters = []
    for i in range(n):
        bestj, bestd = -1, dist_thr
        for j in range(i + min_gap, n):
            d = dist(pts[i], pts[j])
            if d < bestd:
                bestd, bestj = d, j
        if bestj < 0:
            continue
        if (clusters and i - clusters[-1]["i1"] <= 5
                and abs(bestj - clusters[-1]["j_last"]) <= 20):
            c = clusters[-1]
            c["i1"] = i
            c["j_last"] = bestj
            c["jmin"] = min(c["jmin"], bestj)
            c["jmax"] = max(c["jmax"], bestj)
            c["dmin"] = min(c["dmin"], bestd)
        else:
            clusters.append({"i0": i, "i1": i, "jmin": bestj, "jmax": bestj,
                             "j_last": bestj, "dmin": bestd})
    return clusters


def analyze_positions(pts, label, window, ratio):
    """Shared position-based checks for either file. Returns nothing; prints."""
    n = len(pts)
    arc = cumulative_arc(pts)
    spacings = [dist(pts[i], pts[i + 1]) for i in range(n - 1)]
    med = median(spacings)

    print(f"\n=== {label}: {n} points, total arc {arc[-1]:.1f} m, "
          f"median spacing {med:.2f} m ===")

    gaps = [i for i, s in enumerate(spacings)
            if s > GAP_ABS_M and s > GAP_FACTOR * max(med, 1e-6)]
    dups = [i for i, s in enumerate(spacings) if s < DUP_DIST_M]
    reversals = [i for i in range(1, n - 1)
                 if turn_angle_deg(pts[i - 1], pts[i], pts[i + 1]) >= REVERSAL_DEG]
    spurs = find_spur_ranges(pts, arc, window, ratio, SPUR_MIN_ARC_M)

    if spurs:
        print(f"  DETOUR / LOOP ranges (path doubles back — likely the "
              f"'extra points' to delete):")
        for a, b in spurs:
            extra = (arc[b] - arc[a]) - dist(pts[a], pts[b])
            print(f"    points [{a}..{b}]  arc {arc[a]:.1f}->{arc[b]:.1f} m "
                  f"(~{extra:.0f} m of spurious arc)  "
                  f"start xy=({pts[a]['x']:.1f},{pts[a]['y']:.1f})  "
                  f"end xy=({pts[b]['x']:.1f},{pts[b]['y']:.1f})")
    else:
        print("  DETOUR / LOOP ranges: none")

    if reversals:
        print(f"  SHARP REVERSALS (turn >= {REVERSAL_DEG:.0f} deg):")
        for i in reversals:
            ang = turn_angle_deg(pts[i - 1], pts[i], pts[i + 1])
            print(f"    point [{i}]  turn={ang:.0f} deg  arc={arc[i]:.1f} m  "
                  f"xy=({pts[i]['x']:.1f},{pts[i]['y']:.1f})")
    else:
        print("  SHARP REVERSALS: none")

    if gaps:
        print(f"  BIG GAPS (> {GAP_ABS_M:.0f} m and > {GAP_FACTOR:.0f}x median):")
        for i in gaps:
            print(f"    between [{i}] and [{i+1}]  gap={spacings[i]:.1f} m  "
                  f"arc={arc[i]:.1f} m  xy=({pts[i]['x']:.1f},{pts[i]['y']:.1f})")
    else:
        print("  BIG GAPS: none")

    if dups:
        print(f"  NEAR-DUPLICATES (< {DUP_DIST_M} m apart): "
              f"{contiguous_ranges(dups)}")
    else:
        print("  NEAR-DUPLICATES: none")

    loops = find_loops(pts)
    if loops:
        print("  SELF-PROXIMITY LOOPS (path returns near an earlier part — "
              "delete one of the two passes):")
        for c in loops:
            print(f"    points [{c['i0']}..{c['i1']}] come within "
                  f"{c['dmin']:.1f} m of earlier points "
                  f"[{c['jmin']}..{c['jmax']}]  "
                  f"(arc {arc[c['i0']]:.0f}->{arc[c['i1']]:.0f} m)")
    else:
        print("  SELF-PROXIMITY LOOPS: none")

    return arc, spurs


def analyze_dense_extra(samples):
    """Dense-only checks: forward-vector rogues and non-advancing arc."""
    n = len(samples)
    rogues = []
    ghosts = []
    arc_back = []
    for i in range(n - 1):
        a, b = samples[i], samples[i + 1]
        if all(k in a and k in b for k in ("fwd_x", "fwd_y")):
            dot = a["fwd_x"] * b["fwd_x"] + a["fwd_y"] * b["fwd_y"]
            if dot < FWD_ROGUE_DOT:
                rogues.append((i, dot))
        if "global_arc" in a and "global_arc" in b:
            d_arc = b["global_arc"] - a["global_arc"]
            if d_arc < 0:
                arc_back.append((i, d_arc))
            elif d_arc < GHOST_ARC_EPS and dist(a, b) > GHOST_XY_M:
                ghosts.append(i)

    if rogues:
        print(f"  FWD-VECTOR ROGUES (consecutive forward dirs disagree, "
              f"dot < {FWD_ROGUE_DOT}):")
        for i, dot in rogues:
            s = samples[i]
            seg = s.get("segment_idx", "?")
            print(f"    sample [{i}]  dot={dot:+.2f}  "
                  f"global_arc={s.get('global_arc', 0):.1f} m  "
                  f"segment_idx={seg} (raw {seg}->{seg+1 if isinstance(seg,int) else '?'})  "
                  f"xy=({s['x']:.1f},{s['y']:.1f})")
    else:
        print("  FWD-VECTOR ROGUES: none")

    if arc_back:
        print(f"  ARC GOES BACKWARD (global_arc decreases):")
        for i, d in arc_back:
            s = samples[i]
            print(f"    sample [{i}]  d_arc={d:.2f} m  segment_idx="
                  f"{s.get('segment_idx','?')}  xy=({s['x']:.1f},{s['y']:.1f})")
    else:
        print("  ARC GOES BACKWARD: none")

    if ghosts:
        print(f"  GHOST/CLUSTER samples (arc barely advances but xy jumps): "
              f"{contiguous_ranges(ghosts)}")
    else:
        print("  GHOST/CLUSTER samples: none")


def segments_for_dense_range(samples, a, b):
    """Map a dense sample index range to the raw segment_idx values it covers."""
    segs = set()
    for i in range(a, b + 1):
        s = samples[i].get("segment_idx")
        if isinstance(s, int):
            segs.add(s)
    if not segs:
        return None
    return min(segs), max(segs)


def main():
    p = argparse.ArgumentParser(
        description="Flag suspicious points in a quadrant's route files.")
    p.add_argument("--quadrant", required=True)
    p.add_argument("--window", type=int, default=SPUR_WINDOW,
                   help=f"Detour detection window in points (default "
                        f"{SPUR_WINDOW}).")
    p.add_argument("--spur-ratio", type=float, default=SPUR_RATIO,
                   help=f"arc/net-displacement ratio to flag a detour "
                        f"(default {SPUR_RATIO}).")
    args = p.parse_args()

    qdir = SCENARIOS_DIR / args.quadrant
    raw_path = qdir / "route.json"
    dense_path = qdir / "route_dense.json"

    if not raw_path.is_file():
        raise SystemExit(f"{raw_path} not found")
    raw = json.load(open(raw_path, encoding="utf-8")).get("route") or []
    raw_pts = [{"x": float(q["x"]), "y": float(q["y"])} for q in raw]
    _, raw_spurs = analyze_positions(raw_pts, "route.json (raw marks)",
                                     args.window, args.spur_ratio)

    if dense_path.is_file():
        dense = json.load(open(dense_path, encoding="utf-8")).get("samples") or []
        d_pts = [{"x": float(s["x"]), "y": float(s["y"])} for s in dense]
        _, dense_spurs = analyze_positions(d_pts, "route_dense.json (samples)",
                                           args.window, args.spur_ratio)
        analyze_dense_extra(dense)
        if dense_spurs:
            print("\n  Dense detour ranges -> raw segments to inspect:")
            for a, b in dense_spurs:
                segs = segments_for_dense_range(dense, a, b)
                if segs:
                    print(f"    dense [{a}..{b}]  comes from raw "
                          f"segment_idx {segs[0]}..{segs[1]}  "
                          f"(raw waypoints {segs[0]}..{segs[1] + 1})")
    else:
        print(f"\n(no {dense_path.name} to analyze)")

    print("\nTip: the durable fix is to delete the flagged RAW waypoints in "
          "route.json and re-densify; editing route_dense.json directly works "
          "too but is overwritten the next time densification runs.")


if __name__ == "__main__":
    main()
