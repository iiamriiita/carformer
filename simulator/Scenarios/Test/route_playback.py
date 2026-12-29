"""
route_playback.py — Auto-drive a recorded route to verify (and fix) waypoints.

Spawns the ego at the EXACT pose you marked (ego_spawn) and drives it
AUTOMATICALLY along the route with a pure-pursuit steering controller + a
P-controller on speed — no keyboard driving. You just watch. The point is to
confirm the route you recorded with Test/route_recorder.py is sane.

MANUAL FIX-UP (press M). When the automation is about to go wrong — e.g. it
keeps heading straight into a dead-end where your marks were sparse or landed
on the wrong branch — press M to TAKE CONTROL. Drive the correct path yourself
with WASD; the points you drive are captured. Press M again to HAND BACK: the
stretch you just drove REPLACES the bad waypoints in place (splicing onto the
rest of the route where you rejoin it), and automation resumes following the
corrected route. Press Z to save (writes route.json AND re-densifies
route_dense.json). So you can repair the route from inside the playback,
exactly at the spot that fails. (Editing operates on the raw waypoints, so it
is available with --source snap or raw, not dense.)

LANE SNAPPING (the default, --source snap). Your recorded waypoints define the
intended PATH but sit wherever the car wandered — not lane-centred, a bit
wobbly. So by default this tool snaps each marked waypoint onto the nearest
*legal* driving lane centre using CARLA's lane graph and follows that:
  - lane-centred, so the drive is smooth instead of wobbly;
  - direction-filtered, so a mark left-of-centre snaps to the correct
    travel-direction lane, never the oncoming lane;
  - whichever legal lane your mark was nearest to (right lane normally; the
    left lane where you deliberately set up a left turn).

Source modes (--source):
  snap   (default) lane-snapped legal centre line of route.json — editable
  raw              your literal recorded route.json waypoints — editable
  dense            route_dense.json (2 m lane-graph walk) — view only

The car spawns at ego_spawn and begins following at the waypoint NEAREST the
spawn (use --from-start to begin at route[0]).

The pure-pursuit math mirrors common/events/pvha/speed_sweet_spot_automated.py.

Minimap (right panel): raw marks faint, followed line cyan, driven portion
bright green, live green ego dot (+ heading), yellow aim dot, and — while in
MANUAL — the path you're drawing in magenta.

Defaults to localhost:2000 (assumes the SSH tunnel — see Scenarios/CLAUDE.md).
Run from inside the project venv.

Usage:
    python Test/route_playback.py --quadrant NVHA
    python Test/route_playback.py --quadrant NVHA --speed 30
    python Test/route_playback.py --quadrant NVHA --source raw
    python Test/route_playback.py --quadrant NVHA --from-start

Controls:
    (auto)   P         — pause / resume
    M         — take manual control / hand back (splices your drive into route)
    G         — while MANUAL: force-capture a waypoint here
    R         — while MANUAL: toggle reverse
    E         — mark the route's END at the current position (cuts the route
                here); works in auto or while MANUAL. Then press Z.
    Z         — save corrected route.json + re-densify route_dense.json
    Esc / Q   — quit (auto-saves + re-densifies if you made edits)
    while MANUAL: WASD/arrows drive, Space brake
"""

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import carla
import pygame

THIS_DIR = Path(__file__).resolve().parent
SCENARIOS_DIR = THIS_DIR.parent
sys.path.insert(0, str(SCENARIOS_DIR))
sys.path.insert(0, str(THIS_DIR))

from common import camera as camera_mod
from common import ego as ego_mod
from common import world as world_mod

import densify_route
from drive_test import build_minimap, MINIMAP_PANEL_W, MINIMAP_MARGIN


# ----- Defaults -----------------------------------------------------------
DEFAULT_HOST = "localhost"
DEFAULT_PORT = 2000
DEFAULT_TARGET_KMH = 25.0

# ----- Pure-pursuit controller tuning (mirrors speed_sweet_spot_automated) -
LOOKAHEAD_M = 6.0
STEER_GAIN = 1.5
MAX_STEER = 0.85
THROTTLE_GAIN = 0.10
BRAKE_GAIN = 0.07
MAX_THROTTLE = 0.85
MAX_BRAKE = 1.0

NEAREST_WINDOW = 80
SLOWDOWN_DIST_M = 15.0
FINISH_REMAINING_M = 3.0

LANE_HOP_LIMIT = 3          # neighbour lanes to scan when snapping

# Manual fix-up tuning.
MANUAL_CAPTURE_M = 3.0       # capture a corrected waypoint every N m driven
REJOIN_THRESHOLD_M = 8.0     # how close to an original waypoint counts as rejoin
REJOIN_SEARCH_AHEAD = 400    # raw-waypoint window searched for the rejoin point


# ----- Route loading ------------------------------------------------------
def load_route_data(quadrant_dir):
    """Return (full route.json dict, raw_points). raw_points is a list of
    {x,y,z,yaw} dicts (yaw preserved so edits round-trip cleanly)."""
    path = quadrant_dir / "route.json"
    if not path.is_file():
        raise SystemExit(f"[route_playback] {path} not found. Record a route "
                         f"first with Test/route_recorder.py.")
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    pts = [{"x": float(p["x"]), "y": float(p["y"]), "z": float(p.get("z", 0.0)),
            "yaw": float(p.get("yaw", 0.0))} for p in (data.get("route") or [])]
    return data, pts


def load_dense_route(quadrant_dir):
    path = quadrant_dir / "route_dense.json"
    if not path.is_file():
        raise SystemExit(
            f"[route_playback] {path} not found. Densify first, or use "
            f"--source snap / raw.")
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    return [{"x": float(s["x"]), "y": float(s["y"]), "z": float(s.get("z", 0.0))}
            for s in (data.get("samples") or [])]


def load_zone_end_pose(quadrant_dir, zone_id):
    """Look up `zone_id` in <quadrant>/subevent_zones.json and return its END
    pose as {x,y,z,yaw}. Used by --start-after to spawn the ego partway along
    the route (e.g. at the NVHA_01/NVHA_02 boundary) instead of at the route's
    ego_spawn. Lookup-by-id mirrors run_NVHA.py / world_zone_recorder.py."""
    path = quadrant_dir / "subevent_zones.json"
    if not path.is_file():
        raise SystemExit(f"[route_playback] --start-after needs {path}, which "
                         f"does not exist.")
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    entries = data.get("entries") or []
    for e in entries:
        if e.get("id") == zone_id:
            end = e.get("end")
            if not end:
                raise SystemExit(f"[route_playback] zone '{zone_id}' in "
                                 f"{path.name} has no 'end' pose.")
            return {"x": float(end["x"]), "y": float(end["y"]),
                    "z": float(end.get("z", 0.0)),
                    "yaw": float(end.get("yaw", 0.0)),
                    # Route arc of the zone end — used to disambiguate which
                    # pass of a SELF-OVERLAPPING route to start following on.
                    "arc_m_end": (float(e["arc_m_end"])
                                  if e.get("arc_m_end") is not None else None)}
    have = [e.get("id") for e in entries]
    raise SystemExit(f"[route_playback] --start-after zone '{zone_id}' not "
                     f"found in {path.name}. Present ids: "
                     f"{have if have else '(none)'}")


# ----- Lane snapping ------------------------------------------------------
def legal_lane_center(carla_map, x, y, z, route_dir):
    """Snap a marked waypoint to the centre of the nearest *legal* driving
    lane — the closest Driving lane whose forward direction agrees with the
    intended travel direction (route_dir). Rejecting opposing-direction lanes
    keeps the car out of the oncoming lane. Returns {x,y,z}."""
    wp = carla_map.get_waypoint(
        carla.Location(x, y, z), project_to_road=True,
        lane_type=carla.LaneType.Driving,
    )
    if wp is None:
        return {"x": x, "y": y, "z": z}

    candidates = [wp]
    left = wp.get_left_lane()
    hops = 0
    while (left is not None and left.lane_type == carla.LaneType.Driving
           and hops < LANE_HOP_LIMIT):
        candidates.append(left)
        left = left.get_left_lane()
        hops += 1
    right = wp.get_right_lane()
    hops = 0
    while (right is not None and right.lane_type == carla.LaneType.Driving
           and hops < LANE_HOP_LIMIT):
        candidates.append(right)
        right = right.get_right_lane()
        hops += 1

    best = None
    best_d2 = float("inf")
    for c in candidates:
        f = c.transform.get_forward_vector()
        if f.x * route_dir[0] + f.y * route_dir[1] <= 0.0:
            continue
        cl = c.transform.location
        d2 = (cl.x - x) ** 2 + (cl.y - y) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best = c

    if best is None:
        best = wp
    bl = best.transform.location
    return {"x": float(bl.x), "y": float(bl.y), "z": float(bl.z)}


def snap_route_to_legal_lanes(carla_map, raw_pts):
    """Snap every raw waypoint to its legal lane centre. Travel direction at
    point i is taken from the raw marks (i -> i+1)."""
    n = len(raw_pts)
    out = []
    for i in range(n):
        if i < n - 1:
            a, b = raw_pts[i], raw_pts[i + 1]
        else:
            a, b = raw_pts[i - 1], raw_pts[i]
        dx = b["x"] - a["x"]
        dy = b["y"] - a["y"]
        nrm = math.hypot(dx, dy) or 1.0
        rdir = (dx / nrm, dy / nrm)
        out.append(legal_lane_center(carla_map, raw_pts[i]["x"],
                                     raw_pts[i]["y"], raw_pts[i]["z"], rdir))
    return out


# ----- Geometry helpers ---------------------------------------------------
def cumulative_arc(pts):
    arc = [0.0] * len(pts)
    for i in range(1, len(pts)):
        a, b = pts[i - 1], pts[i]
        arc[i] = arc[i - 1] + math.hypot(b["x"] - a["x"], b["y"] - a["y"])
    return arc


def load_dense_total_arc(quadrant_dir):
    """Max global_arc in route_dense.json (the route's full arc length), used to
    normalise a zone's arc_m into a 0..1 route fraction. None if unavailable."""
    path = quadrant_dir / "route_dense.json"
    if not path.is_file():
        return None
    try:
        data = json.load(open(path, encoding="utf-8"))
    except Exception:
        return None
    samples = data.get("samples") or []
    arcs = [float(s.get("global_arc", 0.0)) for s in samples]
    return max(arcs) if arcs else None


def start_index_after_zone(followed, arc, arc_total, spawn_xy, target_frac,
                           radius_m=20.0):
    """Pick the start waypoint for --start-after on a SELF-OVERLAPPING route.

    The one-way route can pass the zone's end pose more than once (e.g. an
    earlier NVHA_02 pass AND the intended NVHA_04 pass). Plain global-nearest
    XY may snap to the wrong (earlier) pass and drive its turn. So: among the
    waypoints within radius_m of the spawn xy (the overlap candidates), choose
    the one whose NORMALISED route arc is closest to target_frac (the zone's
    arc_m_end fraction) — i.e. the intended pass. Falls back to the latest pass
    (max arc), then to plain global-nearest if nothing is near the spawn."""
    sx, sy = spawn_xy
    cands = [i for i in range(len(followed))
             if math.hypot(followed[i]["x"] - sx,
                           followed[i]["y"] - sy) <= radius_m]
    if not cands:
        i, _ = global_nearest_idx(followed, sx, sy)
        return i
    if target_frac is not None and arc_total > 0:
        return min(cands, key=lambda i: abs(arc[i] / arc_total - target_frac))
    return max(cands, key=lambda i: arc[i])


def global_nearest_idx(pts, x, y, start=0, end=None):
    if end is None:
        end = len(pts)
    best_i, best_d2 = start, float("inf")
    for i in range(start, end):
        d2 = (pts[i]["x"] - x) ** 2 + (pts[i]["y"] - y) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_i = i
    return best_i, math.sqrt(best_d2) if best_d2 < float("inf") else float("inf")


def nearest_forward_idx(pts, ego_x, ego_y, start_idx):
    best_i, best_d2 = start_idx, float("inf")
    end = min(len(pts), start_idx + NEAREST_WINDOW)
    for i in range(start_idx, end):
        d2 = (pts[i]["x"] - ego_x) ** 2 + (pts[i]["y"] - ego_y) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_i = i
    return best_i


def lookahead_point(pts, from_idx, lookahead_m):
    acc = 0.0
    i = from_idx
    while i < len(pts) - 1 and acc < lookahead_m:
        a, b = pts[i], pts[i + 1]
        acc += math.hypot(b["x"] - a["x"], b["y"] - a["y"])
        i += 1
    return pts[i]


def compute_steer(loc, yaw_deg, target_xy):
    yaw_rad = math.radians(yaw_deg)
    fwd_x = math.cos(yaw_rad)
    fwd_y = math.sin(yaw_rad)
    dx = target_xy[0] - loc.x
    dy = target_xy[1] - loc.y
    forward_dist = fwd_x * dx + fwd_y * dy
    lateral_signed = fwd_x * dy - fwd_y * dx
    if forward_dist < 0.5:
        return 0.0
    steer = STEER_GAIN * lateral_signed / max(forward_dist, 1.0)
    return max(-MAX_STEER, min(MAX_STEER, steer))


def compute_throttle_brake(target_kmh, real_kmh):
    err = target_kmh - real_kmh
    if err > 0.0:
        return min(MAX_THROTTLE, err * THROTTLE_GAIN), 0.0
    return 0.0, min(MAX_BRAKE, -err * BRAKE_GAIN)


def pose_from_transform(tf):
    return {"x": float(tf.location.x), "y": float(tf.location.y),
            "z": float(tf.location.z), "yaw": float(tf.rotation.yaw)}


def atomic_save(path, payload):
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
        f.write("\n")
    os.replace(tmp, path)


# ----- Args ---------------------------------------------------------------
def parse_args():
    p = argparse.ArgumentParser(
        description="Auto-drive a recorded route to verify (and fix) its "
                    "waypoints.")
    p.add_argument("--quadrant", required=True,
                   help="Quadrant folder name, e.g. NVHA.")
    p.add_argument("--map", default=None,
                   help="Map name. Default: read <quadrant>/config.yaml's "
                        "'map' if present, else the route file's 'map'.")
    p.add_argument("--source", choices=("snap", "raw", "dense"), default="snap",
                   help="What to follow: snap = lane-snapped legal centre line "
                        "(default, editable), raw = literal marks (editable), "
                        "dense = route_dense.json (view only).")
    p.add_argument("--from-start", action="store_true",
                   help="Begin following at route[0] instead of the waypoint "
                        "nearest the spawn.")
    p.add_argument("--start-after", default=None,
                   help="Spawn the ego at the END pose of this zone id in "
                        "<quadrant>/subevent_zones.json (e.g. "
                        "parallel_blockade_01) and begin following at the "
                        "route waypoint nearest that pose — jump ahead to a "
                        "later route section (e.g. NVHA_02) without driving all "
                        "of NVHA_01. Takes precedence over ego_spawn for the "
                        "spawn pose.")
    p.add_argument("--speed", type=float, default=DEFAULT_TARGET_KMH,
                   help=f"Cruise target speed in km/h (default "
                        f"{DEFAULT_TARGET_KMH}).")
    p.add_argument("--no-minimap", action="store_true",
                   help="Hide the top-view minimap side panel.")
    p.add_argument("--host", default=DEFAULT_HOST)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--timeout", type=float, default=world_mod.DEFAULT_TIMEOUT,
                   help=f"CARLA client connection timeout in seconds (default "
                        f"{world_mod.DEFAULT_TIMEOUT:.0f}). Raise it (e.g. 180) "
                        f"on a slow/high-latency link where the initial "
                        f"get_world() handshake can exceed the default.")
    p.add_argument("--width", type=int, default=None,
                   help="Camera/pygame width (default from camera.py).")
    p.add_argument("--height", type=int, default=None,
                   help="Camera/pygame height (default from camera.py).")
    p.add_argument("--sensor-tick", type=float, default=None,
                   help="Seconds between camera frames server-side "
                        "(default from camera.py, ~10 FPS). Raise it to send "
                        "fewer (still full-resolution) frames over a slow "
                        "tunnel, e.g. 0.5 (~2 FPS). The minimap and automated "
                        "driving are unaffected (they use cheap pose RPCs, not "
                        "the camera stream), so route verification still works. "
                        "Omit for full quality onsite.")
    return p.parse_args()


# ----- Main ---------------------------------------------------------------
def main():
    args = parse_args()

    quadrant_dir = SCENARIOS_DIR / args.quadrant
    if not quadrant_dir.is_dir():
        raise SystemExit(f"[route_playback] quadrant folder not found: "
                         f"{quadrant_dir}")
    route_json_path = quadrant_dir / "route.json"

    route_data, raw_pts = load_route_data(quadrant_dir)
    if len(raw_pts) < 2:
        raise SystemExit(f"[route_playback] route.json has {len(raw_pts)} "
                         f"point(s); need >= 2 to drive.")
    ego_spawn = route_data.get("ego_spawn")
    editable = args.source in ("snap", "raw")
    # Full route arc length, to turn a zone's arc_m into a 0..1 route fraction
    # for --start-after self-overlap disambiguation (no CARLA needed).
    dense_total_arc = load_dense_total_arc(quadrant_dir)

    # Resolve the expected map.
    chosen_map = args.map
    if not chosen_map:
        config_path = quadrant_dir / "config.yaml"
        if config_path.is_file():
            import yaml
            with open(config_path, "r", encoding="utf-8") as f:
                cfg = yaml.safe_load(f) or {}
            chosen_map = cfg.get("map")
    if not chosen_map:
        chosen_map = (route_data.get("map") or "").split("/")[-1] or None

    client = None
    vehicle = None
    camera = None

    # State shared with nested helpers.
    followed = []
    arc = []
    arc_total = 0.0
    followed_screen = []
    raw_screen = []
    minimap_base = None
    dirty = False
    start_after_arc = None       # zone arc for --start-after disambiguation

    try:
        client, world = world_mod.connect(
            host=args.host, port=args.port, timeout=args.timeout,
            expect_map=chosen_map, auto_switch=True,
        )
        map_name = world.get_map().name
        print(f"[route_playback] map: {map_name}")
        carla_map = world.get_map()

        # ---- ego spawn ----------------------------------------------------
        # --start-after <zone_id> jumps the ego to that zone's END pose (e.g.
        # to reach the NVHA_02 section without driving all of NVHA_01); it
        # takes precedence over the route's ego_spawn. Otherwise: the marked
        # ego_spawn (EXACT pose), falling back to route[0].
        if args.start_after:
            ze = load_zone_end_pose(quadrant_dir, args.start_after)
            start_after_arc = ze.get("arc_m_end")
            spawn_pose = {
                "x": ze["x"], "y": ze["y"], "z": ze["z"] + 0.3,
                "yaw": ze["yaw"],
            }
            print(f"[route_playback] --start-after '{args.start_after}': "
                  f"spawning at its zone END pose "
                  f"({spawn_pose['x']:.1f}, {spawn_pose['y']:.1f}) "
                  f"yaw={spawn_pose['yaw']:.1f}")
        elif ego_spawn is not None:
            spawn_pose = {
                "x": float(ego_spawn["x"]), "y": float(ego_spawn["y"]),
                "z": float(ego_spawn.get("z", 0.0)) + 0.3,
                "yaw": float(ego_spawn.get("yaw", 0.0)),
            }
            print(f"[route_playback] spawning at marked ego_spawn "
                  f"({spawn_pose['x']:.1f}, {spawn_pose['y']:.1f}) "
                  f"yaw={spawn_pose['yaw']:.1f}")
        else:
            p0, p1 = raw_pts[0], raw_pts[1]
            spawn_pose = {
                "x": p0["x"], "y": p0["y"], "z": p0["z"] + 0.3,
                "yaw": math.degrees(math.atan2(p1["y"] - p0["y"],
                                               p1["x"] - p0["x"])),
            }
            print("[route_playback] no ego_spawn marked; spawning at route[0].")
        vehicle = ego_mod.spawn_ego(world, spawn_pose)

        cam_kwargs = {}
        if args.width is not None:
            cam_kwargs["width"] = args.width
        if args.height is not None:
            cam_kwargs["height"] = args.height
        if args.sensor_tick is not None:
            cam_kwargs["sensor_tick"] = args.sensor_tick
        camera, stream = camera_mod.attach(world, vehicle, **cam_kwargs)
        eff_tick = (args.sensor_tick if args.sensor_tick is not None
                    else camera_mod.DEFAULT_SENSOR_TICK)
        print(f"[route_playback] camera sensor_tick={eff_tick}s "
              f"(~{1.0 / eff_tick:.1f} FPS server-side)")

        pygame.init()
        width = args.width if args.width is not None else camera_mod.DEFAULT_WIDTH
        height = args.height if args.height is not None else camera_mod.DEFAULT_HEIGHT

        minimap = None
        to_screen = None
        road_surf = None
        if not args.no_minimap:
            minimap = build_minimap(world, MINIMAP_PANEL_W, height)
            if minimap is not None:
                to_screen = minimap["to_screen"]
                road_surf = minimap["surface"]
            else:
                print("[route_playback] minimap unavailable; camera only")
        panel_w = MINIMAP_PANEL_W if minimap is not None else 0

        # ---- nested helpers (close over the state above) ------------------
        def set_followed(fp):
            nonlocal followed, arc, arc_total, followed_screen
            followed = fp
            arc = cumulative_arc(followed)
            arc_total = arc[-1] if followed else 0.0
            if minimap is not None:
                followed_screen = [to_screen(p["x"], p["y"]) for p in followed]

        def rebuild_followed():
            if args.source == "raw":
                set_followed([dict(p) for p in raw_pts])
            else:  # snap
                set_followed(snap_route_to_legal_lanes(carla_map, raw_pts))

        def rebuild_minimap_base(start_idx):
            nonlocal minimap_base, raw_screen
            if minimap is None:
                return
            raw_screen = [to_screen(p["x"], p["y"]) for p in raw_pts]
            base = road_surf.copy()
            if args.source != "raw" and len(raw_screen) >= 2:
                pygame.draw.lines(base, (70, 90, 110), False, raw_screen, 1)
            if len(followed_screen) >= 2:
                pygame.draw.lines(base, (60, 160, 200), False, followed_screen, 1)
            pygame.draw.circle(base, (90, 210, 255),
                               followed_screen[start_idx], 4)
            pygame.draw.circle(base, (255, 90, 90), followed_screen[-1], 4)
            minimap_base = base

        def save_and_densify():
            nonlocal dirty
            route_data["route"] = [
                {"x": p["x"], "y": p["y"], "z": p["z"], "yaw": p.get("yaw", 0.0)}
                for p in raw_pts
            ]
            atomic_save(route_json_path, route_data)
            dirty = False
            print(f"[route_playback] saved route.json ({len(raw_pts)} waypoints)")
            print("[route_playback] re-densifying (window may freeze briefly) ...")
            try:
                res = densify_route.run(quadrant=args.quadrant,
                                        host=args.host, port=args.port)
                print(f"[route_playback] densified -> {res['out_path']} "
                      f"({res['n_samples']} samples)")
            except (Exception, SystemExit) as e:
                print(f"[route_playback] densify FAILED ({e}); route.json is "
                      f"saved, route_dense.json may be stale. Re-run "
                      f"Test/densify_route.py --quadrant {args.quadrant}.")

        # ---- build followed line + start index ----------------------------
        if args.source == "dense":
            set_followed(load_dense_route(quadrant_dir))
            source_name = "route_dense.json (view only)"
        else:
            if args.source == "snap":
                print(f"[route_playback] snapping {len(raw_pts)} waypoints to "
                      f"legal lane centres ...")
            rebuild_followed()
            source_name = ("lane-snapped legal centre line"
                           if args.source == "snap" else "route.json (raw)")
        if len(followed) < 2:
            raise SystemExit("[route_playback] followed route has < 2 points.")

        if args.from_start:
            start_idx = 0
        elif args.start_after:
            # SELF-OVERLAP FIX: the one-way route passes this zone's end pose
            # more than once (an earlier NVHA_02 pass AND the intended NVHA_04
            # pass). Global-nearest XY snaps to whichever is closest and can
            # pick the earlier pass -> the car drives its (wrong) turn. Use the
            # zone's route arc to start on the correct (later) pass instead.
            target_frac = (start_after_arc / dense_total_arc
                           if (start_after_arc is not None and dense_total_arc)
                           else None)
            start_idx = start_index_after_zone(
                followed, arc, arc_total,
                (spawn_pose["x"], spawn_pose["y"]), target_frac)
            frac_str = (f"{arc[start_idx] / arc_total * 100:.0f}%"
                        if arc_total else "?")
            if target_frac is not None:
                print(f"[route_playback] --start-after '{args.start_after}': "
                      f"arc-disambiguated start at wp {start_idx} "
                      f"(route {frac_str}; zone arc_m_end={start_after_arc:.0f} "
                      f"of {dense_total_arc:.0f}) — not global-nearest, which "
                      f"could snap to an earlier overlapping pass.")
            else:
                print(f"[route_playback] --start-after '{args.start_after}': "
                      f"no zone arc available; started at wp {start_idx} "
                      f"(route {frac_str}, latest pass near the spawn).")
        else:
            start_idx, _ = global_nearest_idx(followed, spawn_pose["x"],
                                              spawn_pose["y"])
        start_arc = arc[start_idx]
        print(f"[route_playback] following {source_name}: {len(followed)} pts, "
              f"{arc_total:.1f} m; starting at wp {start_idx} "
              f"({arc_total - start_arc:.1f} m ahead)")
        rebuild_minimap_base(start_idx)

        display = pygame.display.set_mode((width + panel_w, height))
        pygame.display.set_caption(f"CARLA route playback — {args.quadrant} "
                                   f"({map_name})")
        clock = pygame.time.Clock()
        font = pygame.font.SysFont("monospace", 14)

        edit_note = ("M=manual fix-up, Z=save+densify"
                     if editable else "edit disabled in dense mode")
        print(f"[route_playback] auto-driving at {args.speed:.0f} km/h. "
              f"P=pause, {edit_note}, Esc/Q=quit.")

        control = carla.VehicleControl()
        progress_idx = start_idx
        mode = "auto"          # "auto" | "manual"
        paused = False
        finished = False
        running = True
        last_log = 0.0

        # Manual fix-up state.
        splice_start = 0
        manual_buf = []
        manual_dist = 0.0
        prev_manual_xy = None

        aim = followed[min(progress_idx, len(followed) - 1)]

        while running:
            clock.tick(60)
            keys = pygame.key.get_pressed()

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key in (pygame.K_ESCAPE, pygame.K_q):
                        running = False
                    elif event.key == pygame.K_p and mode == "auto":
                        paused = not paused
                        print(f"[route_playback] "
                              f"{'PAUSED' if paused else 'RESUMED'}")
                    elif event.key == pygame.K_r and mode == "manual":
                        control.reverse = not control.reverse
                    elif event.key == pygame.K_z:
                        if dirty:
                            save_and_densify()
                            rebuild_minimap_base(start_idx)
                        else:
                            print("[route_playback] nothing to save "
                                  "(no edits since last save).")
                    elif event.key == pygame.K_g and mode == "manual":
                        manual_buf.append(pose_from_transform(
                            vehicle.get_transform()))
                        manual_dist = 0.0
                        print(f"[route_playback] manual +1 "
                              f"({len(manual_buf)} pts in this fix)")
                    elif event.key == pygame.K_e:
                        if not editable:
                            print("[route_playback] end-marking operates on "
                                  "raw waypoints; run with --source snap or "
                                  "raw.")
                        else:
                            if mode == "manual":
                                # Commit the manual drive as the new tail and
                                # stop there (no rejoin) -> this IS the end.
                                manual_buf.append(pose_from_transform(
                                    vehicle.get_transform()))
                                raw_pts[splice_start:] = manual_buf
                                mode = "auto"
                            else:
                                # Cut the route's tail at the current point.
                                cut = min(progress_idx, len(raw_pts) - 1)
                                raw_pts[cut + 1:] = []
                            dirty = True
                            rebuild_followed()
                            progress_idx = len(followed) - 1
                            finished = True
                            rebuild_minimap_base(start_idx)
                            print(f"[route_playback] marked route END here; "
                                  f"route now {len(raw_pts)} waypoints. "
                                  f"Press Z to save.")
                    elif event.key == pygame.K_m:
                        if not editable:
                            print("[route_playback] editing operates on raw "
                                  "waypoints; run with --source snap or raw "
                                  "to fix the route.")
                        elif mode == "auto":
                            # Take control.
                            mode = "manual"
                            paused = False
                            splice_start = progress_idx
                            tf = vehicle.get_transform()
                            manual_buf = [pose_from_transform(tf)]
                            manual_dist = 0.0
                            prev_manual_xy = (tf.location.x, tf.location.y)
                            print(f"[route_playback] MANUAL — drive the correct "
                                  f"path from wp {splice_start}. Press M to hand "
                                  f"back, G to force a point.")
                        else:
                            # Hand back: splice manual_buf into the raw route.
                            tf = vehicle.get_transform()
                            manual_buf.append(pose_from_transform(tf))
                            ej, ed = global_nearest_idx(
                                raw_pts, tf.location.x, tf.location.y,
                                start=splice_start + 1,
                                end=min(len(raw_pts),
                                        splice_start + 1 + REJOIN_SEARCH_AHEAD))
                            if ej is not None and ed <= REJOIN_THRESHOLD_M:
                                raw_pts[splice_start:ej] = manual_buf
                                msg = (f"rejoined original route at old wp "
                                       f"{ej} ({ed:.1f} m)")
                            else:
                                raw_pts[splice_start:] = manual_buf
                                msg = ("no nearby original waypoint ahead; "
                                       "truncated route to your drive")
                            dirty = True
                            rebuild_followed()
                            progress_idx = min(
                                splice_start + len(manual_buf) - 1,
                                len(followed) - 1)
                            rebuild_minimap_base(start_idx)
                            mode = "auto"
                            finished = False
                            print(f"[route_playback] spliced {len(manual_buf)} "
                                  f"corrected pts at wp {splice_start}; {msg}. "
                                  f"Route now {len(raw_pts)} wps. Press Z to "
                                  f"save.")

            tf = vehicle.get_transform()
            loc = tf.location
            yaw_deg = tf.rotation.yaw
            vel = vehicle.get_velocity()
            real_kmh = 3.6 * math.sqrt(vel.x ** 2 + vel.y ** 2 + vel.z ** 2)

            if mode == "manual":
                ego_mod.apply_keyboard_control(vehicle, control, keys)
                # Capture corrected waypoints every MANUAL_CAPTURE_M of travel.
                if prev_manual_xy is not None:
                    manual_dist += math.hypot(loc.x - prev_manual_xy[0],
                                              loc.y - prev_manual_xy[1])
                prev_manual_xy = (loc.x, loc.y)
                if manual_dist >= MANUAL_CAPTURE_M:
                    manual_buf.append(pose_from_transform(tf))
                    manual_dist = 0.0
            else:
                ni = nearest_forward_idx(followed, loc.x, loc.y, progress_idx)
                progress_idx = max(progress_idx, ni)
                aim = lookahead_point(followed, ni, LOOKAHEAD_M)
                remaining_m = max(0.0, arc_total - arc[progress_idx])
                if remaining_m <= FINISH_REMAINING_M:
                    finished = True

                if paused or finished:
                    control.throttle = 0.0
                    control.brake = 1.0
                    control.steer = 0.0
                else:
                    target_kmh = args.speed
                    if remaining_m < SLOWDOWN_DIST_M:
                        target_kmh = args.speed * (remaining_m / SLOWDOWN_DIST_M)
                    control.steer = compute_steer(loc, yaw_deg,
                                                  (aim["x"], aim["y"]))
                    control.throttle, control.brake = compute_throttle_brake(
                        target_kmh, real_kmh)
                control.reverse = False
                control.hand_brake = False
                vehicle.apply_control(control)

            now = time.monotonic()
            if now - last_log > 3.0 and mode == "auto" and not finished:
                span = arc_total - start_arc
                pct = (100.0 * (arc[progress_idx] - start_arc) / span
                       if span else 0.0)
                rem = max(0.0, arc_total - arc[progress_idx])
                print(f"[route_playback] {pct:4.1f}%  wp {progress_idx}/"
                      f"{len(followed) - 1}  {rem:6.1f} m left  "
                      f"speed {real_kmh:4.1f} km/h")
                last_log = now

            # ---- Render -------------------------------------------------
            if stream.surface is not None:
                display.blit(stream.surface, (0, 0))
            else:
                display.fill((20, 20, 30))

            span = arc_total - start_arc
            pct = (100.0 * (arc[progress_idx] - start_arc) / span
                   if span else 0.0)
            if mode == "manual":
                status = f"MANUAL (drawing fix: {len(manual_buf)} pts)"
            elif finished:
                status = "FINISHED — route complete"
            elif paused:
                status = "PAUSED"
            else:
                status = "driving"
            hud_lines = [
                f"Playback [{status}]  src={args.source}"
                f"{'  *unsaved' if dirty else ''}",
                f"Map: {map_name}   Quadrant: {args.quadrant}",
                f"Progress: {pct:4.1f}%  (wp {progress_idx}/{len(followed) - 1})",
                f"Speed: {real_kmh:5.1f} km/h  (target {args.speed:.0f})  "
                f"steer={control.steer:+.2f}",
                ("MANUAL: WASD drive, Space brk, G mark, E end-here, M handback"
                 if mode == "manual"
                 else "P pause | M manual | E mark-end | Z save | Esc quit"),
            ]
            for i, line in enumerate(hud_lines):
                surf = font.render(line, True, (255, 255, 255))
                shadow = font.render(line, True, (0, 0, 0))
                display.blit(shadow, (11, 11 + i * 18))
                display.blit(surf, (10, 10 + i * 18))

            if finished:
                big = pygame.font.SysFont("monospace", 28, bold=True)
                msg = big.render("ROUTE COMPLETE", True, (90, 255, 140))
                display.blit(msg, (width // 2 - msg.get_width() // 2,
                                   height // 2 - 20))

            if minimap is not None and minimap_base is not None:
                panel = minimap_base.copy()

                if mode == "auto" and progress_idx >= start_idx + 1:
                    pygame.draw.lines(panel, (0, 255, 120), False,
                                      followed_screen[start_idx:progress_idx + 1],
                                      2)
                if mode == "manual" and len(manual_buf) >= 2:
                    mseg = [to_screen(p["x"], p["y"]) for p in manual_buf]
                    pygame.draw.lines(panel, (255, 80, 220), False, mseg, 2)

                if mode == "auto":
                    ax, ay = to_screen(aim["x"], aim["y"])
                    pygame.draw.circle(panel, (255, 230, 60), (ax, ay), 3)

                ex, ey = to_screen(loc.x, loc.y)
                hx = ex + int(math.cos(math.radians(yaw_deg)) * 14)
                hy = ey + int(math.sin(math.radians(yaw_deg)) * 14)
                pygame.draw.line(panel, (0, 255, 120), (ex, ey), (hx, hy), 2)
                pygame.draw.circle(panel, (0, 255, 120), (ex, ey), 5)

                label = font.render("cyan=route grn=driven mag=fix",
                                    True, (150, 160, 180))
                panel.blit(label, (MINIMAP_MARGIN, height - 22))

                display.blit(panel, (width, 0))
                pygame.draw.line(display, (60, 60, 70),
                                 (width, 0), (width, height), 1)

            pygame.display.flip()

    finally:
        # Persist edits made during the session (and refresh route_dense.json)
        # so a fix isn't lost on quit. Guarded so it can't block cleanup.
        if dirty:
            print("[route_playback] saving edits on exit ...")
            try:
                save_and_densify()
            except Exception as e:
                print(f"[route_playback] (save-on-exit error: {e})")
        print("[route_playback] cleaning up ...")
        if camera is not None:
            camera_mod.destroy(camera)
        if vehicle is not None:
            ego_mod.destroy(vehicle)
        pygame.quit()
        print("[route_playback] quit")


if __name__ == "__main__":
    main()
