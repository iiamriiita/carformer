"""
densify_route.py -- one-time offline route densification.

Reads <quadrant>/route.json + <quadrant>/config.yaml, walks CARLA's
driving lane graph in small steps between every pair of consecutive
route waypoints, and writes the result to
<quadrant>/route_dense.json.

Why this exists:

The PVHA route was recorded as 132 sparse waypoints. On curved or
elevated sections, consecutive waypoints can be ~36 m apart. The
PVHA_04 handler linearly interpolates lane info between those
sparse samples, which cuts the chord on curved sections -- the
controller's "lane centre" ends up 1-2 m off the actual road. Cars
follow the chord and clip roadblocks that were placed (during
recording) at the REAL lane centre.

Densification fixes this by querying CARLA's lane graph in ~2 m
steps along each sparse segment. The handler then reads dense
samples and the linear interpolation collapses to nearest-neighbour
lookup -- geometry tracks the actual road.

CRITICAL invariant preserved:

The output samples are indexed by the SAME chord-based arc system
the handler uses today. For each dense sample produced inside the
chord between route waypoints i and i+1:

    global_arc = cumulative_arc[i]
               + projection_of_(sample_xy - route[i]_xy)_onto_chord_unit

The projection is clamped to [0, chord_length] so samples that
slightly exceed either chord endpoint don't drift outside the
segment's arc range.

Because cumulative_arc is unchanged, every existing anchor in
roadblocks.json, coins.json, and pvha_*_timeline.json continues to
resolve to the same physical position. Densification only changes
HOW the lane geometry is looked up at a given arc -- not what arc
a given position corresponds to.

Run from Scenarios/:

    python Test/densify_route.py --quadrant PVHA
    python Test/densify_route.py --quadrant PVHA --dry-run
"""

import argparse
import json
import math
import os
import sys
from datetime import datetime, timezone
from pathlib import Path

import carla
import yaml


THIS_DIR = Path(__file__).resolve().parent
SCENARIOS_DIR = THIS_DIR.parent
sys.path.insert(0, str(SCENARIOS_DIR))

from common import world as world_mod  # noqa: E402


DEFAULT_HOST = "localhost"
DEFAULT_PORT = 2000
DEFAULT_STEP_M = 2.0
DEFAULT_MAX_WALK_MULTIPLIER = 3.0

# ---- Per-segment walk guards -------------------------------------------
# These were added after the first densification produced ~13 ghost
# buckets (clusters of samples whose chord_arc got clamped to chord_len
# because the walker overshot B onto a continuation lane or a wrong
# branch). The guards bound the walker to its own chord segment in
# three independent ways:
#
# A: chord-overshoot.   Stop when the walker's projection onto the
#                       chord direction reaches/passes B (so we never
#                       record samples past the segment endpoint).
# B: progress check.    At junctions the picker chooses the option
#                       closest to B, but on tight branches that
#                       option can still lead AWAY from B (the junction
#                       lane sometimes loops out before continuing).
#                       Reject when the picked option's distance to B
#                       isn't smaller than the current waypoint's.
#                       This replaced an earlier forward-vector check
#                       that couldn't distinguish a legitimate sharp
#                       curve from a wrong-branch turn.
# C: lateral excursion. If the walker drifts more than one lane width
#                       perpendicular to the chord, it's off the
#                       expected lane and we should stop -- dropping
#                       the offending just-appended sample.
# D: rogue-fwd filter.  At junctions CARLA's lane graph sometimes
#                       returns a waypoint whose stored forward vector
#                       belongs to the CROSSING lane rather than the
#                       main road. The walker's progress check (B)
#                       still sees the position making progress toward
#                       B, so it correctly continues past. But the
#                       rogue waypoint's transform data must not enter
#                       the file -- the handler's binary-search
#                       interpolation will rotate right_vec 180 deg
#                       across a 6 m window and swerve the car. Guard
#                       D skips the SAMPLE without terminating the
#                       walk. Applied from the second step onward
#                       (the first sample at A is always appended;
#                       its forward vector may legitimately differ
#                       from the chord direction if A sits at the
#                       start of a sharp turn).
CHORD_OVERSHOOT_GUARD = True
LATERAL_REJECTION_LANE_MULTIPLE = 1.0     # reject if lateral > lane_width * this
SAMPLE_FWD_THRESHOLD = 0.3                # cos(72.5 deg) ~ 0.30; Guard D


# =========================================================================
# Arc-length math (same as the handler -- chord-based)
# =========================================================================

def compute_cumulative_arc(route):
    """Sum of chord distances between consecutive route waypoints.
    Matches SpeedSweetSpotAutomatedHandler._compute_cumulative_arc.
    This is the canonical arc system every existing anchor uses;
    densification must NOT change it."""
    n = len(route)
    arc = [0.0] * n
    for i in range(1, n):
        a, b = route[i - 1], route[i]
        arc[i] = arc[i - 1] + math.hypot(b["x"] - a["x"], b["y"] - a["y"])
    return arc


# =========================================================================
# Per-segment lane walk
# =========================================================================

def _fallback_sample(A, chord_ux, chord_uy):
    """Return a single sample at A's xy when CARLA can't find a
    driving lane near A. Forward/right are derived from the chord
    direction so the sample is at least usable."""
    return {
        "x": float(A["x"]), "y": float(A["y"]),
        "z": float(A.get("z", 0.0)),
        "lane_width": 3.5,
        "fwd_x": float(chord_ux), "fwd_y": float(chord_uy),
        "right_x": float(chord_uy), "right_y": float(-chord_ux),
        "chord_arc": 0.0,
    }


def _carla_lane_at(world, xyz):
    """Query CARLA's driving-lane geometry at the given world XYZ.

    Returns a lane-info dict (x, y, z, lane_width, fwd_x, fwd_y,
    right_x, right_y) or None if CARLA can't find a driving lane
    there. Used by the segment-fallback path so endpoint samples
    on degenerate segments still carry true per-lane geometry --
    far better than the chord-perpendicular guess that was used
    before, which placed the synthesized "left lane" inside cross-
    streets on north-south-running segments."""
    loc = carla.Location(float(xyz[0]), float(xyz[1]), float(xyz[2]))
    wp = world.get_map().get_waypoint(
        loc, project_to_road=True, lane_type=carla.LaneType.Driving,
    )
    if wp is None:
        return None
    tf = wp.transform
    fwd = tf.get_forward_vector()
    right = tf.get_right_vector()
    return {
        "x": float(tf.location.x),
        "y": float(tf.location.y),
        "z": float(tf.location.z),
        "lane_width": float(wp.lane_width),
        "fwd_x": float(fwd.x), "fwd_y": float(fwd.y),
        "right_x": float(right.x), "right_y": float(right.y),
    }


def densify_segment(world, A, B, step_m, max_walk_multiplier):
    """Walk CARLA's driving lane from A toward B, returning
    (samples, junction_count, early_termination_flag, dropped_samples,
    skipped_for_fwd).

    samples is a list of per-sample dicts:
      x, y, z, lane_width, fwd_x, fwd_y, right_x, right_y, chord_arc
    where chord_arc is the projection of (sample - A) onto the unit
    chord vector A->B, clamped to [0, chord_length].

    junction_count is the number of wp.next() calls that returned
    more than one option (forks/intersections we resolved by picking
    the option closest to B).

    early_termination_flag is True if the walker hit max_walk_dist
    without arriving near B (suggests a lane-graph problem).

    dropped_samples is the number of samples popped after append by
    Guard C (lateral excursion).

    skipped_for_fwd is the number of samples filtered out by Guard D
    (forward vector disagrees with the chord direction by more than
    ~70 deg -- CARLA returned a junction waypoint whose transform
    belongs to the crossing lane). Guard D doesn't terminate the
    walk; the walker continues past the rogue waypoint and keeps
    appending good samples after.

    Four guards bound the walker:
      A (chord overshoot): break when proj >= chord_len.
      B (progress check): break before stepping into a picked next-wp
        whose distance to B is greater than the current waypoint's
        distance to B (with a 0.1 m tolerance for numerical noise).
        This catches junction lanes that briefly head away from B
        even when their forward direction passes earlier checks.
      C (lateral excursion): pop and break when the walker has drifted
        more than one lane width perpendicular to the chord.
      D (rogue forward filter): skip the sample (without terminating)
        when its forward vector disagrees with the chord direction
        by more than ~70 deg. Always appends the FIRST sample of a
        segment unconditionally; from the second step onward Guard D
        applies.
    See module-level constants for thresholds."""
    carla_map = world.get_map()

    chord_dx = B["x"] - A["x"]
    chord_dy = B["y"] - A["y"]
    chord_len = math.hypot(chord_dx, chord_dy)
    if chord_len < 1e-6:
        # Degenerate: route has a duplicate waypoint. Single sample at A.
        return [_fallback_sample(A, 1.0, 0.0)], 0, False, 0, 0

    chord_ux = chord_dx / chord_len
    chord_uy = chord_dy / chord_len
    # Perpendicular to chord (sign doesn't matter -- we take abs of
    # the projection). Using (-chord_uy, chord_ux) gives the left-of-
    # chord direction in CARLA's left-handed frame.
    perp_x = -chord_uy
    perp_y = chord_ux

    start_loc = carla.Location(
        float(A["x"]), float(A["y"]), float(A.get("z", 0.0)),
    )
    wp = carla_map.get_waypoint(
        start_loc, project_to_road=True,
        lane_type=carla.LaneType.Driving,
    )
    if wp is None:
        return [_fallback_sample(A, chord_ux, chord_uy)], 0, False, 0, 0

    samples = []
    max_walk_dist = max(20.0, chord_len * max_walk_multiplier)
    walked = 0.0
    junction_count = 0
    early_termination = False
    dropped_samples = 0
    skipped_for_fwd = 0
    first_step = True

    while True:
        tf = wp.transform
        loc = tf.location
        fwd = tf.get_forward_vector()
        right = tf.get_right_vector()

        dx = loc.x - A["x"]
        dy = loc.y - A["y"]
        proj = dx * chord_ux + dy * chord_uy
        chord_arc = max(0.0, min(chord_len, proj))
        lateral = abs(dx * perp_x + dy * perp_y)

        # Step 1: append or skip this step's sample.
        #
        # First step is always appended (the sample at A may have a
        # forward vector that legitimately differs from the chord
        # direction if A sits at the start of a sharp turn). From
        # the second step onward, Guard D filters out samples whose
        # forward vector disagrees with the chord direction by more
        # than ~70 deg -- those are CARLA junction waypoints whose
        # transform belongs to the crossing lane. The walker
        # continues past them (it just doesn't append them) so we
        # don't lose progress toward B.
        appended_this_step = False
        if first_step:
            samples.append({
                "x": float(loc.x), "y": float(loc.y), "z": float(loc.z),
                "lane_width": float(wp.lane_width),
                "fwd_x": float(fwd.x), "fwd_y": float(fwd.y),
                "right_x": float(right.x), "right_y": float(right.y),
                "chord_arc": chord_arc,
            })
            appended_this_step = True
            first_step = False
        else:
            fwd_dot_chord = (float(fwd.x) * chord_ux
                             + float(fwd.y) * chord_uy)
            if fwd_dot_chord >= SAMPLE_FWD_THRESHOLD:
                samples.append({
                    "x": float(loc.x), "y": float(loc.y),
                    "z": float(loc.z),
                    "lane_width": float(wp.lane_width),
                    "fwd_x": float(fwd.x), "fwd_y": float(fwd.y),
                    "right_x": float(right.x), "right_y": float(right.y),
                    "chord_arc": chord_arc,
                })
                appended_this_step = True
            else:
                skipped_for_fwd += 1

        # Step 2: Guard A -- chord overshoot. Terminate even if this
        # step's sample wasn't appended (Guard D may have skipped it);
        # we've reached the segment endpoint and further steps would
        # be past B along the chord.
        if CHORD_OVERSHOOT_GUARD and proj >= chord_len:
            break

        # Step 3: Guard C -- lateral excursion. The walker has drifted
        # more than one lane width off the chord. Pop the offending
        # sample if it was appended this step (otherwise nothing to
        # pop -- Guard D already filtered it). Always terminate.
        lateral_limit = (max(float(wp.lane_width), 3.5)
                         * LATERAL_REJECTION_LANE_MULTIPLE)
        if lateral > lateral_limit:
            if appended_this_step:
                samples.pop()
                dropped_samples += 1
            break

        # Step 4: existing Euclidean proximity to B (keeps the old
        # behaviour for the typical case where the walker arrives at
        # B without overshooting).
        dist_to_B = math.hypot(B["x"] - loc.x, B["y"] - loc.y)
        if dist_to_B < max(step_m, 1.5):
            break

        # Step 5: hard cap on walked distance (outer safety net).
        if walked >= max_walk_dist:
            early_termination = True
            break

        # Step 6: take the next step. Pick the option closest to B at
        # junctions, then apply Guard B before committing.
        try:
            options = wp.next(float(step_m))
        except Exception:
            options = []
        if not options:
            # Lane graph ran out before we reached B. Stop here.
            break

        if len(options) == 1:
            picked = options[0]
        else:
            junction_count += 1
            picked = min(options, key=lambda nwp: math.hypot(
                nwp.transform.location.x - B["x"],
                nwp.transform.location.y - B["y"],
            ))

        # Guard B (progress check): the picked option must take us
        # CLOSER to B than the current waypoint is. If it doesn't,
        # it's a wrong branch leading us away from B (intersection
        # lane shooting off perpendicular, etc.). A small tolerance
        # of 0.1 m absorbs numerical noise without admitting genuine
        # regressions.
        #
        # An earlier version of this guard compared the picked
        # option's forward vector to the chord direction. That was
        # too strict -- it couldn't tell a legitimate sharp curve
        # apart from a wrong-branch turn (both have forward vectors
        # well off the chord direction at the moment of the turn).
        # Distance-to-B reduction is a cleaner geometric signal:
        # any path TO B must, eventually, reduce distance-to-B.
        current_dist_to_B = math.hypot(
            B["x"] - loc.x, B["y"] - loc.y,
        )
        picked_loc = picked.transform.location
        picked_dist_to_B = math.hypot(
            B["x"] - picked_loc.x, B["y"] - picked_loc.y,
        )
        if picked_dist_to_B > current_dist_to_B + 0.1:
            break

        wp = picked
        walked += step_m

    return (samples, junction_count, early_termination,
            dropped_samples, skipped_for_fwd)


# =========================================================================
# Post-process rogue filter
# =========================================================================

def _post_filter_rogues(samples, threshold=0.5, neighbor_agreement=0.7):
    """Remove samples whose forward direction spikes against BOTH
    immediate arc-order neighbors while the neighbors agree with
    each other.

    Catches CARLA junction waypoints whose stored transform belongs
    to the crossing lane. Guard D inside densify_segment can't fully
    eliminate these because the FIRST sample of every segment is
    appended unconditionally (to preserve legitimate sharp-turn
    starts), and a route waypoint that happens to sit at a junction
    becomes the first sample of its segment.

    The post-process pass is segment-boundary-independent: it operates
    on the fully-assembled, arc-sorted sample list, so it catches both
    first-sample-of-segment rogues AND any rogue that Guard D somehow
    let through.

    Spike-detection logic per candidate sample i:
      - cur.fwd dot prev.fwd < threshold     (cur disagrees with prev)
      - cur.fwd dot next.fwd < threshold     (cur disagrees with next)
      - prev.fwd dot next.fwd > neighbor_agreement   (neighbors agree)
    All three must hold. The third clause prevents false positives in
    the middle of a smooth turn where every adjacent pair disagrees
    by a small angle but the cumulative change across two samples is
    real (and the prev-next dot is then ALSO low). Only when neighbors
    agree but the middle disagrees with both is the middle a spike.

    Returns (filtered_samples, n_removed)."""
    if len(samples) < 3:
        return samples, 0
    keep = [True] * len(samples)
    for i in range(1, len(samples) - 1):
        prev = samples[i - 1]
        cur = samples[i]
        nxt = samples[i + 1]
        dot_prev = (cur["fwd_x"] * prev["fwd_x"]
                    + cur["fwd_y"] * prev["fwd_y"])
        dot_next = (cur["fwd_x"] * nxt["fwd_x"]
                    + cur["fwd_y"] * nxt["fwd_y"])
        dot_neighbors = (prev["fwd_x"] * nxt["fwd_x"]
                         + prev["fwd_y"] * nxt["fwd_y"])
        if (dot_prev < threshold
                and dot_next < threshold
                and dot_neighbors > neighbor_agreement):
            keep[i] = False
    filtered = [s for s, k in zip(samples, keep) if k]
    return filtered, len(samples) - len(filtered)


# =========================================================================
# Atomic save
# =========================================================================

def atomic_save(path, payload):
    """Write to <path>.tmp then os.replace -- never corrupts the file
    on crash."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
        f.write("\n")
    os.replace(tmp, path)


def utc_now_iso():
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


# =========================================================================
# Main
# =========================================================================

def parse_args():
    p = argparse.ArgumentParser(
        description="Densify a quadrant's sparse route by walking "
                    "CARLA's driving-lane graph between waypoints.")
    p.add_argument("--quadrant", required=True,
                   help="Quadrant folder name, e.g. PVHA.")
    p.add_argument("--host", default=DEFAULT_HOST)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--step-m", type=float, default=DEFAULT_STEP_M,
                   help="Walk step length in metres (default 2.0).")
    p.add_argument("--max-walk-multiplier", type=float,
                   default=DEFAULT_MAX_WALK_MULTIPLIER,
                   help="Hard cap on walk distance per segment, as a "
                        "multiple of chord length (default 3.0).")
    p.add_argument("--dry-run", action="store_true",
                   help="Print summary, don't write the file.")
    return p.parse_args()


def _run(args):
    quadrant_dir = SCENARIOS_DIR / args.quadrant
    if not quadrant_dir.is_dir():
        raise SystemExit(f"Quadrant folder not found: {quadrant_dir}")

    route_path = quadrant_dir / "route.json"
    if not route_path.is_file():
        raise SystemExit(f"route.json not found at {route_path}")
    with open(route_path, "r", encoding="utf-8") as f:
        route_data = json.load(f)
    route = route_data.get("route") or []
    if len(route) < 2:
        raise SystemExit(
            f"Route at {route_path} has {len(route)} waypoints; need >=2."
        )

    config_path = quadrant_dir / "config.yaml"
    expected_map = None
    if config_path.is_file():
        with open(config_path, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}
        expected_map = cfg.get("map")

    cumulative_arc = compute_cumulative_arc(route)
    total_chord_arc = cumulative_arc[-1]
    print(f"[densify] route: {len(route)} waypoints, "
          f"total chord arc {total_chord_arc:.2f} m")
    print(f"[densify] step={args.step_m:.2f} m, "
          f"max_walk_multiplier={args.max_walk_multiplier:.1f}x chord")

    client, world = world_mod.connect(
        host=args.host, port=args.port,
        expect_map=expected_map, auto_switch=True,
    )
    map_name = world.get_map().name
    print(f"[densify] map: {map_name}")

    all_samples = []
    n_sparse_segments_warned = 0
    n_early_termination = 0
    n_segments_with_junctions = 0
    n_fallback_segments = 0
    total_dropped_samples = 0
    total_skipped_for_fwd = 0
    samples_per_segment = []

    for i in range(len(route) - 1):
        A, B = route[i], route[i + 1]
        chord_len = cumulative_arc[i + 1] - cumulative_arc[i]
        samples, n_junctions, early, dropped, skipped_fwd = densify_segment(
            world, A, B, args.step_m, args.max_walk_multiplier,
        )
        if n_junctions:
            n_segments_with_junctions += 1
        if early:
            n_early_termination += 1
        total_dropped_samples += dropped
        total_skipped_for_fwd += skipped_fwd

        # Fallback for very-undersampled non-trivial segments. The
        # handler's binary search needs at least two samples per
        # segment; if a guard fired immediately and left us with
        # 0 or 1 samples on a chord > 5 m, synthesize endpoints at
        # A and B. Each endpoint's lane info is queried from CARLA
        # directly (so the synthesized geometry matches the actual
        # road there) -- the chord-perpendicular guess used before
        # placed the "left lane" inside cross-streets on segments
        # whose chord ran north-south next to an intersection, which
        # broke rb_01 avoidance on lap 1. Chord-derived defaults
        # are used only as a fallback-of-the-fallback when CARLA
        # also can't find a driving lane at the endpoint.
        fell_back_this_segment = False
        if len(samples) < 2 and chord_len > 5.0:
            print(f"[densify] FALLBACK segment {i}->{i+1} chord="
                  f"{chord_len:.1f}m: walker produced {len(samples)} "
                  f"sample(s), synthesizing endpoints at A and B")
            chord_dx = B["x"] - A["x"]
            chord_dy = B["y"] - A["y"]
            chord_ux_f = chord_dx / chord_len
            chord_uy_f = chord_dy / chord_len

            A_lane = _carla_lane_at(world,
                                     (A["x"], A["y"], A.get("z", 0.0)))
            B_lane = _carla_lane_at(world,
                                     (B["x"], B["y"], B.get("z", 0.0)))
            if A_lane is None:
                A_lane = {
                    "x": float(A["x"]), "y": float(A["y"]),
                    "z": float(A.get("z", 0.0)),
                    "lane_width": 3.5,
                    "fwd_x": chord_ux_f, "fwd_y": chord_uy_f,
                    "right_x": chord_uy_f, "right_y": -chord_ux_f,
                }
            if B_lane is None:
                B_lane = {
                    "x": float(B["x"]), "y": float(B["y"]),
                    "z": float(B.get("z", 0.0)),
                    "lane_width": 3.5,
                    "fwd_x": chord_ux_f, "fwd_y": chord_uy_f,
                    "right_x": chord_uy_f, "right_y": -chord_ux_f,
                }
            A_lane["chord_arc"] = 0.0
            B_lane["chord_arc"] = chord_len
            samples = [A_lane, B_lane]
            n_fallback_segments += 1
            fell_back_this_segment = True

        # Stamp each sample with its global_arc and segment_idx.
        for s in samples:
            s_out = dict(s)
            s_out["global_arc"] = float(
                cumulative_arc[i] + s["chord_arc"]
            )
            s_out["segment_idx"] = i
            # Drop the per-segment chord_arc -- only global_arc matters
            # in the output file. (Keep it inside the per-segment list
            # for debugging if needed.)
            s_out.pop("chord_arc", None)
            all_samples.append(s_out)
        samples_per_segment.append(len(samples))

        walked_estimate = (len(samples) - 1) * args.step_m
        drop_str = f", dropped={dropped}" if dropped else ""
        if skipped_fwd:
            drop_str += f", skipped_fwd={skipped_fwd}"
        # Suppress the "undersampled" WARN if we already printed a
        # FALLBACK line for this segment -- the fallback message
        # already conveys the situation.
        if (chord_len > 15.0 and len(samples) < 3
                and not fell_back_this_segment):
            n_sparse_segments_warned += 1
            print(f"[densify] WARN segment {i}->{i+1} chord="
                  f"{chord_len:.1f}m: only {len(samples)} sample(s)"
                  f"{drop_str}")
        elif not fell_back_this_segment:
            print(f"[densify] segment {i}->{i+1} chord="
                  f"{chord_len:.1f}m: {len(samples)} samples, "
                  f"{n_junctions} junctions, walked "
                  f"~{walked_estimate:.1f}m"
                  + (" [EARLY]" if early else "")
                  + drop_str)

    # Safety: sort by global_arc (should already be monotonic across
    # segments because cumulative_arc is, and within-segment samples
    # have chord_arc clamped to [0, chord_len], so monotonicity is
    # almost guaranteed -- but sorting is cheap insurance).
    all_samples.sort(key=lambda s: s["global_arc"])

    # Post-process pass: drop samples whose forward direction spikes
    # against both arc-order neighbors. Catches the rogue waypoints
    # that Guard D inside densify_segment can't filter -- those are
    # always the FIRST sample of a segment (route waypoint sits at a
    # junction; first samples are appended unconditionally to keep
    # legitimate sharp-turn starts). This pass is segment-boundary-
    # independent so it catches them regardless of position.
    all_samples, n_post_filtered = _post_filter_rogues(all_samples)
    print(f"[densify] post-process removed {n_post_filtered} rogue "
          f"sample(s) (samples whose fwd direction spikes against "
          f"both arc-neighbors)")

    # End-of-run summary.
    if samples_per_segment:
        ns = samples_per_segment
        s_min = min(ns); s_max = max(ns)
        s_mean = sum(ns) / len(ns)
        n_dense = sum(1 for n in ns if n > 5)
    else:
        s_min = s_max = 0; s_mean = 0.0; n_dense = 0

    print()
    print(f"[densify] total samples: {len(all_samples)} from "
          f"{len(route) - 1} segments (sparse route had {len(route)} "
          f"waypoints)")
    print(f"[densify] per-segment samples: "
          f"min={s_min}, max={s_max}, mean={s_mean:.2f}")
    print(f"[densify] segments with >5 samples (genuinely sparse "
          f"curves): {n_dense}")
    print(f"[densify] segments with junctions encountered: "
          f"{n_segments_with_junctions}")
    print(f"[densify] segments with early termination warnings: "
          f"{n_early_termination}")
    print(f"[densify] segments flagged sparse-but-undersampled: "
          f"{n_sparse_segments_warned}")
    print(f"[densify] total dropped samples (Guard C lateral pops): "
          f"{total_dropped_samples}")
    print(f"[densify] total samples skipped for wrong forward "
          f"direction (Guard D): {total_skipped_for_fwd}")
    print(f"[densify] segments using linear-fallback endpoints: "
          f"{n_fallback_segments}")

    payload = {
        "quadrant": args.quadrant,
        "generated_utc": utc_now_iso(),
        "map": map_name,
        "source_route_waypoints": len(route),
        "total_chord_arc_m": float(total_chord_arc),
        "step_m": float(args.step_m),
        "total_dropped_samples": int(total_dropped_samples),
        "total_skipped_for_fwd": int(total_skipped_for_fwd),
        "total_post_filtered": int(n_post_filtered),
        "fallback_segments": int(n_fallback_segments),
        "samples": all_samples,
    }

    out_path = quadrant_dir / "route_dense.json"

    if args.dry_run:
        print()
        print(f"[densify] --dry-run: would write "
              f"{out_path.relative_to(SCENARIOS_DIR)} "
              f"({len(all_samples)} samples)")
        # Preview first and last few.
        for label, items in (("first 3", all_samples[:3]),
                              ("last 3", all_samples[-3:])):
            print(f"[densify] preview {label}:")
            for s in items:
                print(f"    global_arc={s['global_arc']:>8.2f}  "
                      f"x={s['x']:>8.2f}  y={s['y']:>8.2f}  "
                      f"segment_idx={s['segment_idx']}")
        return {"out_path": None, "n_samples": len(all_samples),
                "n_route_waypoints": len(route), "dry_run": True}

    atomic_save(out_path, payload)
    print(f"[densify] wrote {out_path.relative_to(SCENARIOS_DIR)} "
          f"({len(all_samples)} samples, {len(route)} route waypoints)")
    return {"out_path": out_path, "n_samples": len(all_samples),
            "n_route_waypoints": len(route), "dry_run": False}


def run(quadrant, host=DEFAULT_HOST, port=DEFAULT_PORT,
        step_m=DEFAULT_STEP_M, max_walk_multiplier=DEFAULT_MAX_WALK_MULTIPLIER,
        dry_run=False):
    """Importable entrypoint for the per-quadrant densification flow.

    Reads <quadrant>/route.json (+ config.yaml for the expected map), walks
    CARLA's driving-lane graph between consecutive route waypoints, and
    writes <quadrant>/route_dense.json. This is exactly what the CLI does;
    `main()` is a thin wrapper around it so other tools (e.g.
    Test/route_recorder.py) can densify a just-recorded route in-process.

    Returns a dict: {"out_path", "n_samples", "n_route_waypoints", "dry_run"}.
    Raises SystemExit on missing folder / route preconditions (same as the
    CLI). Callers that must not be aborted should catch it."""
    args = argparse.Namespace(
        quadrant=quadrant, host=host, port=port, step_m=step_m,
        max_walk_multiplier=max_walk_multiplier, dry_run=dry_run,
    )
    return _run(args)


def main():
    _run(parse_args())


if __name__ == "__main__":
    main()
