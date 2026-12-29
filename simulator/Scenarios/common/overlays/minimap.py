"""
minimap.py — Heading-up minimap HUD overlay for NVLA (and any free-roam scenario).

Precomputes the road network from CARLA's lane-graph topology once at startup,
then draws a small overhead map each frame showing roads in the vehicle's
vicinity with the ego marker always pointing up (heading-up orientation).

Usage pattern (mirrors lane_edges.py):
    minimap.precompute(world)                              # once, at handler init
    minimap.draw(display, ego_x, ego_y, yaw_deg, w, h)    # each frame

There is ONE view: heading-up, ego-centred, MINIMAP_RADIUS_M to the panel
edge. The old north-up "fit the whole route in the panel" view and the big
centred route-preview popup were removed 2026-08-03 — see the NVLA appendix.

TWO KINDS OF BLUE LINE can be drawn in that view, both optional:

  * FORWARD PATH (`update_path`) — a short nav line walked live along the
    ego's own lane, taking a RANDOM branch at each junction. Purely
    cosmetic: it exists so the driver doesn't feel they are driving
    aimlessly. Maintained incrementally so the random turns stay stable,
    and rebuilt only when the driver deviates from it.
  * ROUTE (`set_route`) — the long procedural "cosmetic route" to a
    destination, used by nvla_02. This IS drawn, arc-windowed to the
    panel, and it takes precedence over the forward path whenever a route
    is installed. The Traffic Manager does not follow it, and that is the
    point: the car drifting off the planned line and the map visibly
    recalculating is the event's whole premise.

Exactly one of the two is ever drawn — route if one is set, forward path
otherwise. Two blue lines disagreeing on one panel is worse than either.

Standalone inspection mode (pan/zoom the full road network):
    python common/overlays/minimap.py --inspect [--host H] [--port P]

Map-agnostic; works for any CARLA map.
"""

import math
import os
import pickle
import random
import time

import carla
import pygame


# ── Layout ────────────────────────────────────────────────────────────────────
# 2026-07-31: panel size/margin + the palette below (small minimap AND the
# route-preview popup) were brought in line with NVHA's nav_minimap.py
# (NAV_SIZE/NAV_MARGIN/NAV_BG/NAV_BORDER/NAV_ROAD_GREY/NEON_BLUE) at the
# owner's request, so the two quadrants' on-screen maps read as one visual
# family; the "TURN LEFT"/"TURN RIGHT" instruction (detect_turns, ported
# below) was added to both for the same reason. This is visual + guidance-UI
# parity ONLY — the cosmetic-route generation, reroute detection, and
# is_on_route logic are untouched; this module's underlying design
# (procedural route, not NVHA's fixed recorded path) stays exactly as it was.

MINIMAP_SIZE_PX = 300        # 2026-08-11 (owner): 220 -> 300 — on the 32:9
                             # 3840x1080 panel the top-right map sits far from
                             # the driver's gaze, so it is magnified (same
                             # world coverage, bigger pixels). Matches NVHA's
                             # NAV_SIZE.
MINIMAP_MARGIN_PX = 12       # matches NVHA's NAV_MARGIN
# When True, draw()/draw_eta() are no-ops and the map is rendered instead
# by common/overlays/hud_cluster.py as the left module of its bottom panel
# (set by hud_cluster.configure from a quadrant's `hud:` block).
DOCKED = False
# The panel is MINIMAP_SIZE_PX wide with the ego centred, so the scale is
# (SIZE/2)/RADIUS px per metre: 150/110 ~= 1.36 px/m, which is NVHA's
# NAV_PPM. All map-drawing quadrants render at the same scale (NVHA still
# uses its own module, nav_minimap.py). Raise this to zoom OUT.
MINIMAP_RADIUS_M = 110.0     # world metres from the ego to the panel edge

# ── Visual ────────────────────────────────────────────────────────────────────

NEON_BLUE = (60, 140, 255)   # matches NVHA's NEON_BLUE — the minimap's
                             # route + ego color, small map AND popup alike

BG_COLOR = (10, 15, 25, 170)      # was (10, 14, 20, 180); matches NVHA's NAV_BG
BORDER_COLOR = (90, 130, 190)     # was (60, 220, 255, 160); matches NAV_BORDER
BORDER_WIDTH_PX = 1               # was 2; matches NVHA's border width
ROAD_COLOR = (110, 115, 125)      # was (160, 170, 180, 200); matches NAV_ROAD_GREY
ROAD_WIDTH_PX = 3                 # matches NVHA's NAV_ROAD_WIDTH_PX (scaled
                                  # with the 300 px panel)

# Small-minimap ego marker (2026-07-31): a plain white-fill / blue-outline
# triangle with NO halo, matching NVHA's nav_minimap ego exactly.
MM_EGO_FILL = (255, 255, 255)
MM_EGO_OUTLINE = NEON_BLUE
MM_EGO_TIP_PX = 13   # NVHA: int(round(6 * NAV_EGO_SCALE(2.2)))
MM_EGO_BASE_PX = 11  # NVHA: int(round(5 * NAV_EGO_SCALE(2.2)))

# ── Route overlay ─────────────────────────────────────────────────────────────

ROUTE_COLOR = (60, 140, 255)    # was (255, 140, 40) orange; matches NVHA's
                                # NEON_BLUE route color
ROUTE_WIDTH_PX = 8              # matches NVHA's NAV_ROUTE_WIDTH_PX (scaled
                                # with the 300 px panel)
# Portion already driven, drawn behind the ego in grey.
# How far ahead of the ego the cosmetic route is drawn. The panel edge is
# MINIMAP_RADIUS_M away and the corners are ~1.41x that, so this is that with
# margin — enough to fill the panel, small enough that a 25 km route costs a
# few dozen transformed points per frame instead of ~5000. Re-derive it if
# MINIMAP_RADIUS_M changes (110 -> corner 156 m -> 180 with margin).
ROUTE_DRAW_AHEAD_M = 180.0

ROUTE_TRAVERSED_COLOR = (120, 130, 145)
ROUTE_TRAVERSED_WIDTH_PX = 2

# ── ETA readout (sits directly under the panel) ──────────────────────────────

ETA_COLOR = (255, 225, 60)        # yellow, matches NVHA's NAV_ETA_COLOR
ETA_BG = (10, 15, 25, 170)        # same backing as the panel
ETA_BORDER = (90, 130, 190)
ETA_FONT_PX = 23                  # scaled with the 300 px panel (was 17 at 220)
ETA_GAP_PX = 6                    # vertical gap below the panel
ETA_PAD_Y_PX = 4

# ── Forward nav path (the live "line ahead of you") ──────────────────────────
# Walked along the ego's OWN lane with a random branch at each junction, so
# the driver always has something to follow. Kept short on purpose: the panel
# only shows MINIMAP_RADIUS_M (110 m to the edge, ~156 m to a corner), so
# anything beyond that is walked and transformed for nothing, and a longer
# walk self-intersects more often on small maps. PATH_AHEAD_M is left at 250
# deliberately: the surplus is the buffer that keeps the line from running
# short at speed between extends, and it costs client-side CPU only.

PATH_AHEAD_M = 250.0           # target length kept ahead of the ego
PATH_BEHIND_M = 60.0           # tail retained behind the ego
PATH_STEP_M = 3.0              # waypoint walk granularity
PATH_MAX_EXTENDS_PER_CALL = 4  # bounds a post-freeze catch-up burst
PATH_DEVIATE_M = 25.0          # lateral distance that counts as "off path"
PATH_DEVIATE_HOLD_S = 1.0      # ...and it must hold this long (anti-thrash)
PATH_REBUILD_COOLDOWN_S = 3.0
PATH_MIN_SPEED_MPS = 0.5       # a stationary car never churns the walk
PATH_NO_REENTER_M = 200.0      # don't re-enter a road left within this arc
PATH_UTURN_DOT = -0.3          # reject branch candidates folding back

# ── Outward-progress bias (see _choose_branch) ───────────────────────────
# Uniform-random branching wanders: MEASURED over 25 km walks on Town11, a
# random walk ends only 15-24% of the walked distance from where it started,
# because it keeps folding back through the same few blocks. Preferring the
# branch that leads furthest from the route's origin roughly doubles that
# (42%). Off unless a caller passes it, so BASELINE is untouched.
#
# A STRAIGHT-ahead bias is NOT a substitute — 70% straight measured WORSE
# than doing nothing (16.5%): it forfeits the turns that lead out of a
# neighbourhood while keeping you in it.

OUTWARD_PROBE_M = 60.0         # look this far down each candidate to judge
                               # which way it actually leads
PATH_PROBE_MAX_CANDS = 4       # hard bound: <= this many next() calls/branch
PATH_EXTEND_BUDGET_S = 0.004   # _path_extend wall-clock guard: a quarter of
                               # the 16.7 ms frame at 60 fps

# ── Cosmetic-route length control (see generate_route_to_destination) ────────

ROUTE_MAX_RETARGETS = 10       # re-aims after reaching a destination / stalling
                               # (the escalation ladder alone consumes ~3)
ROUTE_STALL_GAIN_M = 100.0     # a retarget adding less than this is a stall
ROUTE_BUILD_BUDGET_S = 2.0     # hard wall-clock guard on the whole build

# ── Turn detection + "TURN LEFT"/"TURN RIGHT" instruction ────────────────────
# 2026-07-31: ported from NVHA's nav_minimap.detect_turns/NavGuidance
# algorithm — same idea (arc-uniform resample -> per-step curvature ->
# merge -> threshold), kept as a LOCAL duplicate rather than a cross-import
# from common.events.nvha, matching this repo's established
# duplicate-then-maybe-extract-later convention (see CLAUDE.md §26 on
# common/intro_sequence.py's history). Runs on the cosmetic route's
# arc-length parameterization computed in set_route(). Direction convention
# unchanged from NVHA: CARLA is left-handed, so a POSITIVE heading delta is
# a RIGHT turn.

TURN_LOOKAHEAD_M = 50.0        # instruction appears this far before the turn
TURN_RESAMPLE_M = 5.0          # uniform arc step for heading estimation
TURN_CURVE_DEG_PER_M = 2.5     # per-step curvature that counts as turning
TURN_MIN_ANGLE_DEG = 45.0      # total group heading change to be a "turn"
TURN_GAP_M = 12.0              # merge turning steps closer than this
TURN_MAX_STEP_DEG = 100.0      # bigger per-step deltas = data artifact, skip
TURN_FONT_PX = 21              # scaled with the 300 px panel (was 16 at 220);
                               # matches NVHA's NAV_TURN_FONT_PX
TURN_COLOR = (255, 255, 255)
TURN_TEXT_SHADOW = (0, 0, 0)

_font_cache = {}

# ── YAML-driven tuning ────────────────────────────────────────────────────────
# The literals above render the config defaults (size_px: 300, zoom: 1.0).
# configure() recomputes them from the quadrant config.yaml `minimap:` block —
# run_segment.py calls it once at startup, before any draw. All strokes,
# fonts and the ego triangle were tuned at the 220 px reference panel and
# scale with size_px; zoom changes world coverage only.

_REF_SIZE_PX = 220.0
_REF_RADIUS_M = 110.0


def configure(cfg):
    """Apply the `minimap:` block from the quadrant config.yaml.

    Keys (all optional):
      size_px: panel edge in px (default 300; 220 = pre-2026-08-11 look).
               Lines/fonts/ego scale with it; world coverage is unchanged.
      zoom:    extra magnification at fixed panel size (default 1.0);
               >1 shows less world bigger, <1 shows more world smaller.
    """
    global MINIMAP_SIZE_PX, MINIMAP_RADIUS_M, ROUTE_WIDTH_PX, ROAD_WIDTH_PX
    global ROUTE_TRAVERSED_WIDTH_PX, MM_EGO_TIP_PX, MM_EGO_BASE_PX
    global ETA_FONT_PX, TURN_FONT_PX, ROUTE_DRAW_AHEAD_M, PATH_AHEAD_M
    if not isinstance(cfg, dict):
        return
    size = int(cfg.get("size_px", MINIMAP_SIZE_PX))
    zoom = float(cfg.get("zoom", 1.0))
    k = size / _REF_SIZE_PX
    MINIMAP_SIZE_PX = size
    MINIMAP_RADIUS_M = _REF_RADIUS_M / max(zoom, 1e-3)
    ROUTE_WIDTH_PX = max(1, round(6 * k))
    ROAD_WIDTH_PX = max(1, round(2 * k))
    ROUTE_TRAVERSED_WIDTH_PX = max(1, round(2 * k))
    MM_EGO_TIP_PX = max(4, round(6 * 1.6 * k))
    MM_EGO_BASE_PX = max(3, round(5 * 1.6 * k))
    ETA_FONT_PX = max(10, round(17 * k))
    TURN_FONT_PX = max(10, round(14 * k)) + 2   # NVHA parity: text + 2
    # Re-derive the radius-dependent route/path windows (corner = radius*sqrt2
    # + stroke margin; the walk buffer keeps its 250 m floor — see above).
    corner = MINIMAP_RADIUS_M * 1.42
    ROUTE_DRAW_AHEAD_M = corner + 25.0
    PATH_AHEAD_M = max(250.0, corner + 95.0)


def _font_for(size):
    if size not in _font_cache:
        pygame.font.init()
        _font_cache[size] = pygame.font.SysFont("monospace", size, bold=True)
    return _font_cache[size]


def _draw_centered_text(surf, text, color, y, font_px, panel_w):
    """Render *text* horizontally centered on *surf* (width panel_w) at
    vertical offset y, with a 1px drop shadow."""
    font = _font_for(font_px)
    txt = font.render(text, True, color)
    shadow = font.render(text, True, TURN_TEXT_SHADOW)
    x = (panel_w - txt.get_width()) // 2
    surf.blit(shadow, (x + 1, y + 1))
    surf.blit(txt, (x, y))


def _compute_arcs(route_xy):
    """Cumulative arc length (metres) parallel to route_xy, arcs[0] == 0.0."""
    arcs = [0.0]
    for i in range(1, len(route_xy)):
        dx = route_xy[i][0] - route_xy[i - 1][0]
        dy = route_xy[i][1] - route_xy[i - 1][1]
        arcs.append(arcs[-1] + math.sqrt(dx * dx + dy * dy))
    return arcs


def _detect_turns(xs, ys, arcs, step_m=TURN_RESAMPLE_M):
    """Scan a route for real TURNS (junction-grade heading changes — not
    gentle bends). See NVHA's nav_minimap.detect_turns for the full
    rationale; this is the same algorithm applied to NVLA's cosmetic route.

    Returns [{'arc_start', 'arc_end', 'dir' ('left'|'right'), 'angle_deg'}]
    sorted by arc_start."""
    n = len(xs)
    if n < 3:
        return []
    total = arcs[-1] - arcs[0]
    if total < 3 * step_m:
        return []

    rx, ry, ra = [], [], []
    j = 0
    steps = int(total / step_m)
    for k in range(steps + 1):
        a = arcs[0] + min(k * step_m, total)
        while j < n - 2 and arcs[j + 1] <= a:
            j += 1
        a0, a1 = arcs[j], arcs[j + 1]
        t = 0.0 if a1 <= a0 else min(1.0, max(0.0, (a - a0) / (a1 - a0)))
        rx.append(xs[j] + (xs[j + 1] - xs[j]) * t)
        ry.append(ys[j] + (ys[j + 1] - ys[j]) * t)
        ra.append(a)

    m = len(rx)
    if m < 3:
        return []
    headings = [math.atan2(ry[i + 1] - ry[i], rx[i + 1] - rx[i])
                for i in range(m - 1)]
    turns = []
    cur = None  # [arc_start, arc_end, total_delta_deg]

    def _close(group):
        if group is not None and abs(group[2]) >= TURN_MIN_ANGLE_DEG:
            turns.append({"arc_start": group[0], "arc_end": group[1],
                          "dir": "right" if group[2] > 0 else "left",
                          "angle_deg": group[2]})

    for i in range(1, m - 1):
        delta = math.degrees(
            (headings[i] - headings[i - 1] + math.pi) % (2 * math.pi)
            - math.pi)
        if abs(delta) > TURN_MAX_STEP_DEG:
            continue    # reversal artifact, not a turn
        if abs(delta) / step_m < TURN_CURVE_DEG_PER_M:
            continue
        if cur is not None and ra[i] - cur[1] <= TURN_GAP_M:
            cur[1] = ra[i]
            cur[2] += delta
        else:
            _close(cur)
            cur = [ra[i], ra[i], delta]
    _close(cur)
    return turns


def _turn_label(turn):
    return "<< TURN LEFT" if turn["dir"] == "left" else "TURN RIGHT >>"

# ── Precompute ────────────────────────────────────────────────────────────────

WAYPOINT_SPACING_M = 5.0

# ── Module-level cache ────────────────────────────────────────────────────────

_road_polylines = []        # list[list[tuple[float, float]]]
_polyline_bboxes = []       # list[(min_x, min_y, max_x, max_y)] parallel to the above
_polyline_road_ids = []     # list[int] — road_id per polyline (parallel to _road_polylines)
_minimap_surface = None     # reused each frame to avoid allocation

_route_polyline = []        # list[tuple[float, float]] — cosmetic route
_route_cells = set()        # set[(cx, cy)] — 20 m grid cells for off-route detection
_route_progress_idx = 0     # index into _route_polyline: everything before is traversed

_route_arcs = []            # list[float] — cumulative arc length, parallel to _route_polyline
_route_turns = []           # list[dict] — detected turns for the current route, sorted by arc_start
_active_turn = None         # upcoming turn dict, or None (updated in update_route_progress)
_parking_marker = None      # (x, y) of a registered parking destination

# ── Forward nav path state (see update_path) ─────────────────────────────────
# Kept SEPARATE from the route state on purpose: routing set_route() on every
# trim/extend would reset _route_progress_idx to 0, re-run _detect_turns and
# regenerate an "old route" ghost every frame.
_path_polyline = []         # list[(x, y)] — the drawn nav line
_path_wps = []              # parallel carla.Waypoint list, used to extend
_path_roads = []            # parallel (road_id, lane_id), for the deviate test
_path_rng = None            # seeded random.Random for branch choice
_path_last_xy = None        # ego position at the last extend
_path_deviate_since = None  # monotonic time the ego first looked off-path
_path_last_rebuild = 0.0
_path_origin_xy = None      # where THIS path started — the outward-bias datum.
                            # Set in _path_build and never touched by
                            # trim/extend: if it tracked the ego it would
                            # collapse to zero over a 250 m line and the bias
                            # would do nothing.

# Diagnostics for the branch chooser, logged by the handlers at teardown.
_path_stats = {"branches": 0, "probe_calls": 0}

ROUTE_CELL_SIZE = 20.0

_CACHE_DIR = os.path.join(os.path.dirname(__file__), ".minimap_cache")


def _cache_path(map_name):
    safe = map_name.rsplit("/", 1)[-1]
    return os.path.join(_CACHE_DIR, f"{safe}_{WAYPOINT_SPACING_M:.0f}m.pkl")


def is_precomputed():
    return len(_road_polylines) > 0


# v3 (2026-08-03): the cache now also stores a per-polyline bounding box.
# The per-frame cull used to recompute min/max over every point of every
# polyline — measured at 6.26 ms/frame on Town11 (144k points), 38% of the
# 16.7 ms budget at 60 fps. Reading precomputed bboxes instead: 0.123 ms.
_CACHE_VERSION = 3


def _bbox(polyline):
    xs = [p[0] for p in polyline]
    ys = [p[1] for p in polyline]
    return (min(xs), min(ys), max(xs), max(ys))


def precompute(world, rebuild=False):
    """Load road polylines from disk cache, or generate and cache them.

    Pass rebuild=True to force regeneration (e.g. after changing the
    junction filtering logic).

    Returns the number of polyline segments cached (for a startup log line).
    """
    global _road_polylines, _polyline_road_ids, _polyline_bboxes

    carla_map = world.get_map()
    cache_file = _cache_path(carla_map.name)

    if not rebuild and os.path.exists(cache_file):
        with open(cache_file, "rb") as f:
            data = pickle.load(f)
        if isinstance(data, dict) and data.get("version") == _CACHE_VERSION:
            _road_polylines = data["polylines"]
            _polyline_road_ids = data["road_ids"]
            _polyline_bboxes = data["bboxes"]
            return len(_road_polylines)
        # Old format — force rebuild.
        print("[minimap] cache format outdated, rebuilding...")

    _road_polylines = []
    _polyline_road_ids = []
    _polyline_bboxes = []
    all_wps = carla_map.generate_waypoints(WAYPOINT_SPACING_M)

    if not all_wps:
        return 0

    # For junction connector roads, keep only one lane per road_id
    # (the innermost — smallest |lane_id|) so intersections look
    # connected without the multi-lane arc clutter.
    junction_keep_lane = {}
    for wp in all_wps:
        if not wp.is_junction:
            continue
        rid = wp.road_id
        if rid not in junction_keep_lane or abs(wp.lane_id) < abs(junction_keep_lane[rid]):
            junction_keep_lane[rid] = wp.lane_id

    buckets = {}
    for wp in all_wps:
        if wp.is_junction:
            if wp.lane_id != junction_keep_lane.get(wp.road_id):
                continue
        key = (wp.road_id, wp.lane_id, wp.section_id)
        if key not in buckets:
            buckets[key] = []
        buckets[key].append(wp)

    for key in buckets:
        wps = buckets[key]
        wps.sort(key=lambda w: w.s)
        polyline = [
            (w.transform.location.x, w.transform.location.y) for w in wps
        ]
        if len(polyline) >= 2:
            _road_polylines.append(polyline)
            _polyline_road_ids.append(key[0])
            _polyline_bboxes.append(_bbox(polyline))

    os.makedirs(_CACHE_DIR, exist_ok=True)
    with open(cache_file, "wb") as f:
        pickle.dump({
            "version": _CACHE_VERSION,
            "polylines": _road_polylines,
            "road_ids": _polyline_road_ids,
            "bboxes": _polyline_bboxes,
        }, f)

    return len(_road_polylines)


def set_route(route_xy, start_xy=None, end_xy=None):
    """Install the long cosmetic route — the planned line to a destination.

    Once set it becomes THE drawn line (see draw()), and it is also the
    source for the ETA and for is_on_route()/reroute. start_xy/end_xy are
    accepted for call-site compatibility but are not rendered: start/end
    markers are meaningless in a 150 m ego-centred view."""
    global _route_polyline
    global _route_cells, _route_progress_idx
    global _route_arcs, _route_turns, _active_turn

    # Recorded routes can contain uneven point spacing (sometimes over 10 m).
    # Densify every segment for a continuous cosmetic/navigation line.
    dense_route = []
    for start, end in zip(route_xy, route_xy[1:]):
        if not dense_route:
            dense_route.append(start)
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        segment_m = math.hypot(dx, dy)
        samples = max(1, int(math.ceil(segment_m / 1.0)))
        for index in range(1, samples + 1):
            fraction = index / samples
            dense_route.append((
                start[0] + dx * fraction,
                start[1] + dy * fraction,
            ))
    if route_xy:
        if not dense_route:
            dense_route = list(route_xy)

    _route_polyline = dense_route
    _route_progress_idx = 0
    cs = ROUTE_CELL_SIZE
    _route_cells = set((int(px // cs), int(py // cs)) for px, py in _route_polyline)

    # Arc-length parameterization + turn detection for the "TURN LEFT" /
    # "TURN RIGHT" instruction.
    _route_arcs = _compute_arcs(_route_polyline)
    xs = [p[0] for p in _route_polyline]
    ys = [p[1] for p in _route_polyline]
    _route_turns = _detect_turns(xs, ys, _route_arcs) if len(_route_polyline) >= 3 else []
    _active_turn = None


def set_parking_marker(x, y):
    """Show a green P marker for the registered parking destination."""
    global _parking_marker
    _parking_marker = (float(x), float(y))


def clear_parking_marker():
    global _parking_marker
    _parking_marker = None


def clear_route():
    global _route_polyline
    global _route_cells, _route_progress_idx
    global _route_arcs, _route_turns, _active_turn
    _route_polyline = []
    _route_cells = set()
    _route_progress_idx = 0
    _route_arcs = []
    _route_turns = []
    _active_turn = None


def remaining_route_m(ego_x, ego_y):
    """Metres of cosmetic route still ahead of the ego.

    Uses a FRESH nearest-point search rather than _route_progress_idx: that
    index is monotonic with a 200-point lookahead window, so as soon as the
    Traffic Manager takes a branch the route didn't predict it stalls, and
    an ETA derived from it would freeze instead of counting down. Returns
    0.0 when there is no route.
    """
    if not _route_polyline or not _route_arcs:
        return 0.0
    best_i, best_d2 = 0, float("inf")
    for i, (px, py) in enumerate(_route_polyline):
        d2 = (ego_x - px) ** 2 + (ego_y - py) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_i = i
    return max(0.0, _route_arcs[-1] - _route_arcs[best_i])


def route_progress(ego_x, ego_y):
    """(metres from the ego to its current point on the route, metres of route
    left from there), or None without a route. Call update_route_progress()
    first. The first value also grows when the ego jumps ahead on the route."""
    if not _route_polyline or not _route_arcs:
        return None
    i = _route_progress_idx
    return (math.dist((ego_x, ego_y), _route_polyline[i]),
            _route_arcs[-1] - _route_arcs[i])


def update_route_progress(ego_x, ego_y):
    """Advance the traversed-route index to the route point nearest the ego,
    and refresh the upcoming-turn instruction (_active_turn).

    Only moves forward (monotonic).  Searches a 200-point lookahead window
    from the current index so it's O(200) per frame regardless of route length.
    """
    global _route_progress_idx, _active_turn
    if not _route_polyline:
        return
    end = min(len(_route_polyline), _route_progress_idx + 200)
    best_i = _route_progress_idx
    best_d2 = float("inf")
    for i in range(_route_progress_idx, end):
        px, py = _route_polyline[i]
        d2 = (ego_x - px) ** 2 + (ego_y - py) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_i = i
    _route_progress_idx = best_i

    _active_turn = None
    if _route_turns and _route_arcs:
        ego_arc = _route_arcs[best_i]
        for t in _route_turns:
            if t["arc_start"] - TURN_LOOKAHEAD_M > ego_arc:
                break               # sorted — nothing further can be active
            if ego_arc < t["arc_end"]:
                _active_turn = t
                break


# ── Forward nav path ─────────────────────────────────────────────────────────

def clear_path():
    """Drop the forward nav path. MUST be called from a handler's teardown —
    this is module-global state and a leftover line would otherwise ghost
    into the next event (including BASELINE, which never sets one)."""
    global _path_polyline, _path_wps, _path_roads
    global _path_last_xy, _path_deviate_since
    global _path_origin_xy, _path_stats
    _path_polyline = []
    _path_wps = []
    _path_roads = []
    _path_last_xy = None
    _path_deviate_since = None
    _path_origin_xy = None
    _path_stats = {"branches": 0, "probe_calls": 0}


def has_path():
    return len(_path_polyline) >= 2


def path_stats():
    """Copy of the branch-chooser counters (see _path_stats)."""
    return dict(_path_stats)


def _path_heading_ok(i0, ego_yaw_deg, min_dot):
    """True when the line's direction at index i0 roughly matches the ego's
    heading. Guards the TM-push / roadblock accessors against a line the
    ego is facing AWAY from (post-dodge awkward pose, U-turn, wrong-turn
    escape before the walker's deviation rebuild kicks in): lateral
    distance alone cannot catch it, and feeding the TM a backwards path is
    exactly what read as 'autopilot goes haywire' (owner, 2026-08-19)."""
    if ego_yaw_deg is None:
        return True
    j = min(i0 + 1, len(_path_polyline) - 1)
    i = j - 1
    ax, ay = _path_polyline[i]
    bx, by = _path_polyline[j]
    d = math.hypot(bx - ax, by - ay)
    if d < 1e-6:
        return True
    yaw = math.radians(ego_yaw_deg)
    dot = ((bx - ax) / d) * math.cos(yaw) + ((by - ay) / d) * math.sin(yaw)
    return dot >= min_dot


def path_locations_ahead(ego_x, ego_y, min_spacing_m=20.0, max_points=12,
                         min_lead_m=10.0, max_lateral_m=30.0,
                         ego_yaw_deg=None, min_heading_dot=0.5):
    """carla.Location list along the forward nav line ahead of the ego,
    subsampled for TrafficManager.set_path (BASELINE: the autopilot follows
    the drawn blue line — 2026-08-11, owner).

    Starts at the path point nearest the ego, skips the first min_lead_m so
    no location lands behind/under the vehicle, then keeps one point per
    min_spacing_m of arc, capped at max_points. Locations come from the
    walker's own waypoints (wp.transform.location), so z is road-correct on
    slopes. Returns [] when there is no usable line: walker absent, ego more
    than max_lateral_m off it (stale line awaiting the deviation rebuild),
    ego heading >60° off the line's direction (pass ego_yaw_deg — see
    _path_heading_ok), or fewer than 2 keepable points. max_lateral_m sits
    just above PATH_DEVIATE_M so ordinary in-lane offsets still yield a
    path while a pre-rebuild stale line does not.
    """
    if len(_path_wps) < 2:
        return []
    i0, lateral = _path_nearest(ego_x, ego_y)
    if lateral > max_lateral_m:
        return []
    if not _path_heading_ok(i0, ego_yaw_deg, min_heading_dot):
        return []
    out = []
    walked = 0.0
    since_keep = None   # None until the lead-in is consumed
    for i in range(i0, len(_path_wps)):
        if i > i0:
            ax, ay = _path_polyline[i - 1]
            bx, by = _path_polyline[i]
            step = math.hypot(bx - ax, by - ay)
            walked += step
            if since_keep is not None:
                since_keep += step
        if walked < min_lead_m:
            continue
        if since_keep is None or since_keep >= min_spacing_m:
            out.append(_path_wps[i].transform.location)
            since_keep = 0.0
            if len(out) >= max_points:
                break
    return out if len(out) >= 2 else []


def path_waypoint_at_arc(ego_x, ego_y, ahead_m, max_lateral_m=30.0,
                         junction_escape_m=15.0,
                         ego_yaw_deg=None, min_heading_dot=0.5):
    """(carla.Waypoint, unit (fx, fy) travel dir) ~ahead_m along the forward
    nav line from the ego's nearest point — the placement anchor for
    roadblocks that must sit WHERE THE LINE LEADS (BASELINE, 2026-08-12:
    the graph-walk planner picks the straightest branch at junctions, the
    walker picks its own, so the two occasionally disagreed and the block
    spawned off the guided route).

    Junction waypoints are escaped by sliding FURTHER ALONG THE LINE (never
    onto another road). Returns None when the line is absent, the ego is
    more than max_lateral_m off it (stale, awaiting rebuild), heading >60°
    off the line's direction (pass ego_yaw_deg — a U-turned participant
    must not get a block behind them), the line does not extend ahead_m
    yet, or only junction points remain.
    """
    if len(_path_wps) < 2:
        return None
    i0, lateral = _path_nearest(ego_x, ego_y)
    if lateral > max_lateral_m:
        return None
    if not _path_heading_ok(i0, ego_yaw_deg, min_heading_dot):
        return None
    walked, idx = 0.0, None
    for i in range(i0 + 1, len(_path_wps)):
        ax, ay = _path_polyline[i - 1]
        bx, by = _path_polyline[i]
        walked += math.hypot(bx - ax, by - ay)
        if walked >= ahead_m:
            idx = i
            break
    if idx is None:
        return None
    extra = 0.0
    while (_path_wps[idx].is_junction and idx + 1 < len(_path_wps)
            and extra < junction_escape_m):
        ax, ay = _path_polyline[idx]
        bx, by = _path_polyline[idx + 1]
        extra += math.hypot(bx - ax, by - ay)
        idx += 1
    if _path_wps[idx].is_junction:
        return None
    ax, ay = _path_polyline[idx - 1]
    bx, by = _path_polyline[idx]
    d = math.hypot(bx - ax, by - ay)
    if d < 1e-6:
        return None
    return _path_wps[idx], ((bx - ax) / d, (by - ay) / d)


def _path_seed_rng(seed):
    global _path_rng
    if _path_rng is None:
        _path_rng = random.Random(seed)


def _wp_forward(wp):
    try:
        f = wp.transform.get_forward_vector()
        n = math.hypot(f.x, f.y)
        if n < 1e-6:
            return None
        return (f.x / n, f.y / n)
    except Exception:
        return None


def _probe_ahead(wp, dist_m=OUTWARD_PROBE_M):
    """Where a candidate's lane leads, dist_m on. None if it ends first.

    One `wp.next(d)` call, not a chained walk: next(d) already walks the lane
    graph internally, and a chained walk would need its own branch policy —
    which is the very thing being decided.
    """
    try:
        nx = wp.next(dist_m)
    except Exception:
        nx = None
    _path_stats["probe_calls"] += 1
    if not nx:
        return None
    loc = nx[0].transform.location
    return (loc.x, loc.y)


def _choose_branch(wp, cands, recent_roads, rng, origin_xy=None,
                   outward_bias=0.0):
    """THE single branch chooser, used by BOTH the drawn nav line
    (_path_next_wp) and the long cosmetic route (generate_lane_route).

    These were a near-verbatim duplicate. They are one function now because
    they diverged silently once already, and the drawn line and the route
    should agree about where the drive is going.

    With outward_bias=0.0 this is BEHAVIOURALLY IDENTICAL to the
    pre-2026-08-04 code, down to the RNG draw sequence — exactly one
    rng.choice over the same pool. That is a tested invariant, and it is
    what keeps BASELINE (which subclasses both NVLA handlers) unchanged.
    """
    # ── S0: no decision to make. The overwhelming majority of steps at
    # PATH_STEP_M = 3.0. Everything below only runs at a real branch.
    if len(cands) == 1:
        return cands[0]
    _path_stats["branches"] += 1

    # ── S1: hard filters (unchanged pre-2026-08-04 behaviour).
    cur_fwd = _wp_forward(wp)
    viable = []
    for c in cands:
        if (c.road_id, c.lane_id) in recent_roads:
            continue                       # don't fold back onto the road we left
        cf = _wp_forward(c)
        if cur_fwd is not None and cf is not None:
            if cf[0] * cur_fwd[0] + cf[1] * cur_fwd[1] < PATH_UTURN_DOT:
                continue                   # U-turn
        viable.append(c)
    # `or cands` only fires when every branch is a U-turn or a road we just
    # left, where taking one beats stalling.
    pool = viable or cands

    # ── S2: no bias configured — the old path, exactly.
    if outward_bias <= 0.0 or origin_xy is None or len(pool) < 2:
        return rng.choice(pool)

    # ── S3: outward-progress bias. One rng draw per branch, so a given seed
    # still reproduces; the probe only runs on the branches that survive S1,
    # bounded at PATH_PROBE_MAX_CANDS. The truncation is by heading alignment
    # (deterministic, no RNG) so the cap can never cost us the straight-on
    # option.
    if len(pool) > PATH_PROBE_MAX_CANDS:
        if cur_fwd is not None:
            def _align(c):
                cf = _wp_forward(c) or (0.0, 0.0)
                return cf[0] * cur_fwd[0] + cf[1] * cur_fwd[1]
            pool = sorted(pool, key=_align, reverse=True)
        pool = pool[:PATH_PROBE_MAX_CANDS]

    if rng.random() >= outward_bias:
        return rng.choice(pool)

    probes = [_probe_ahead(c) for c in pool]

    def _outward(i):
        p = probes[i]
        if p is None:
            return -math.inf
        return math.hypot(p[0] - origin_xy[0], p[1] - origin_xy[1])

    return pool[max(range(len(pool)), key=_outward)]


def _path_next_wp(wp, recent_roads, origin_xy=None, outward_bias=0.0):
    """One step along the lane graph for the drawn nav line. Falls back to a
    lane change when the lane simply ends (common at merges)."""
    try:
        cands = list(wp.next(PATH_STEP_M) or [])
    except Exception:
        cands = []
    if not cands:
        # Lane ended — try a neighbouring driving lane before giving up.
        for getter in ("get_right_lane", "get_left_lane"):
            try:
                n = getattr(wp, getter)()
            except Exception:
                n = None
            if n is not None and n.lane_type == carla.LaneType.Driving:
                return n
        return None
    return _choose_branch(wp, cands, recent_roads, _path_rng,
                          origin_xy=origin_xy, outward_bias=outward_bias)


def _path_build(carla_map, ego_loc, ego_yaw_deg, outward_bias=0.0):
    """Walk a fresh path forward from the ego. Direction is resolved against
    the CAR's heading (not the lane's recorded direction) using the same
    test as nvla_drive._road_point_ahead, so 'ahead' means ahead of the car
    even when driving against a lane's nominal direction."""
    global _path_polyline, _path_wps, _path_roads, _path_origin_xy
    try:
        wp = carla_map.get_waypoint(ego_loc, project_to_road=True,
                                    lane_type=carla.LaneType.Driving)
    except Exception:
        wp = None
    if wp is None:
        return False

    yaw = math.radians(ego_yaw_deg)
    ego_fwd = (math.cos(yaw), math.sin(yaw))
    lane_fwd = _wp_forward(wp)
    if lane_fwd is not None:
        along = lane_fwd[0] * ego_fwd[0] + lane_fwd[1] * ego_fwd[1]
        if along < 0.0:
            # Driving against the lane — flip to the opposite-direction lane
            # if there is one, so next() walks the way the car is pointing.
            for getter in ("get_left_lane", "get_right_lane"):
                try:
                    n = getattr(wp, getter)()
                except Exception:
                    n = None
                if (n is not None and n.lane_type == carla.LaneType.Driving
                        and (_wp_forward(n) or (0, 0))[0] * ego_fwd[0]
                        + (_wp_forward(n) or (0, 0))[1] * ego_fwd[1] > 0.0):
                    wp = n
                    break

    loc = wp.transform.location
    _path_polyline = [(loc.x, loc.y)]
    _path_wps = [wp]
    _path_roads = [(wp.road_id, wp.lane_id)]
    # The outward-bias datum is where THIS path began, fixed for its lifetime.
    # Deliberately not updated by trim/extend: tracking the ego would collapse
    # the "am I getting anywhere" distance to ~0 over a 250 m line.
    _path_origin_xy = (loc.x, loc.y)
    _path_extend(PATH_AHEAD_M, outward_bias=outward_bias)
    return len(_path_polyline) >= 2


def _path_extend(target_ahead_m, max_steps=None, outward_bias=0.0):
    """Grow the front of the path until target_ahead_m of it lies ahead of
    the last point. Bounded so a catch-up burst can't stall a frame."""
    if not _path_wps:
        return
    if max_steps is None:
        max_steps = int(target_ahead_m / PATH_STEP_M) + 4
    grown = 0.0
    steps = 0
    # Wall-clock guard as well as the step bound: the probe makes a branch
    # cost up to 12 next() calls, so the step count alone no longer bounds
    # the time. Contract: update_path never eats more than a quarter-frame.
    t0 = time.monotonic()
    while grown < target_ahead_m and steps < max_steps:
        steps += 1
        if (steps & 7) == 0 and time.monotonic() - t0 > PATH_EXTEND_BUDGET_S:
            break
        # Roads touched within the last PATH_NO_REENTER_M of the path.
        recent = set(_path_roads[-int(PATH_NO_REENTER_M / PATH_STEP_M):])
        nxt = _path_next_wp(_path_wps[-1], recent,
                            origin_xy=_path_origin_xy,
                            outward_bias=outward_bias)
        if nxt is None:
            break
        nloc = nxt.transform.location
        px, py = _path_polyline[-1]
        grown += math.hypot(nloc.x - px, nloc.y - py)
        _path_polyline.append((nloc.x, nloc.y))
        _path_wps.append(nxt)
        _path_roads.append((nxt.road_id, nxt.lane_id))


def _path_nearest(ego_x, ego_y):
    """(index of the path point nearest the ego, its distance). Pure."""
    best_i, best_d2 = 0, float("inf")
    for i, (px, py) in enumerate(_path_polyline):
        d2 = (ego_x - px) ** 2 + (ego_y - py) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_i = i
    return best_i, math.sqrt(best_d2)


def _path_trim(ego_x, ego_y):
    """Drop points more than PATH_BEHIND_M behind the ego, and report the
    index nearest the ego plus how much path is left ahead of it.

    Only call this when the ego is actually ON the path — trimming against
    a far-away ego collapses the line to a remnant before the deviation
    hysteresis has decided whether to rebuild.
    """
    global _path_polyline, _path_wps, _path_roads
    if len(_path_polyline) < 2:
        return 0, 0.0
    best_i, _ = _path_nearest(ego_x, ego_y)
    keep = max(0, best_i - int(PATH_BEHIND_M / PATH_STEP_M))
    if keep:
        _path_polyline = _path_polyline[keep:]
        _path_wps = _path_wps[keep:]
        _path_roads = _path_roads[keep:]
        best_i -= keep
    ahead = 0.0
    for i in range(best_i, len(_path_polyline) - 1):
        ax, ay = _path_polyline[i]
        bx, by = _path_polyline[i + 1]
        ahead += math.hypot(bx - ax, by - ay)
    return best_i, ahead


def update_path(carla_map, ego_loc, ego_yaw_deg, speed_mps=0.0,
                reverse=False, seed=1107, outward_bias=0.0):
    """Maintain the forward nav path. Call once per frame; internally cheap.

    Incremental by design: the path is trimmed behind and extended in front,
    so the random branch already chosen at a junction STAYS chosen. A full
    rebuild happens only when the driver has clearly gone a different way —
    guarded by a lateral threshold, a hold time and a cooldown, because a
    bare distance test thrashes at junctions where roads run 15 m apart.

    carla_map must be a cached world.get_map() — never call get_map() per
    frame.

    `outward_bias` steers the walk away from folding back on itself (see
    _choose_branch). It defaults to inert, so every existing caller —
    including BASELINE, which subclasses the NVLA handlers — keeps exactly
    its old behaviour.
    """
    global _path_last_xy, _path_deviate_since, _path_last_rebuild
    if carla_map is None:
        return
    _path_seed_rng(seed)
    now = time.monotonic()
    ego_x, ego_y = ego_loc.x, ego_loc.y

    if not has_path():
        if now - _path_last_rebuild >= PATH_REBUILD_COOLDOWN_S:
            _path_last_rebuild = now
            _path_build(carla_map, ego_loc, ego_yaw_deg,
                        outward_bias=outward_bias)
            _path_last_xy = (ego_x, ego_y)
        return

    # Deviation is decided BEFORE any trimming: far from the line laterally
    # AND not on any road the line uses. A stationary or reversing car never
    # triggers a rebuild.
    _, lateral = _path_nearest(ego_x, ego_y)
    off = lateral > PATH_DEVIATE_M
    if off:
        try:
            wp = carla_map.get_waypoint(ego_loc, project_to_road=True,
                                        lane_type=carla.LaneType.Driving)
            if wp is not None and (wp.road_id, wp.lane_id) in set(_path_roads):
                off = False
        except Exception:
            pass
    if off and speed_mps >= PATH_MIN_SPEED_MPS and not reverse:
        if _path_deviate_since is None:
            _path_deviate_since = now
        elif (now - _path_deviate_since >= PATH_DEVIATE_HOLD_S
                and now - _path_last_rebuild >= PATH_REBUILD_COOLDOWN_S):
            _path_last_rebuild = now
            _path_deviate_since = None
            _path_build(carla_map, ego_loc, ego_yaw_deg,
                        outward_bias=outward_bias)
            _path_last_xy = (ego_x, ego_y)
            return
    else:
        _path_deviate_since = None

    if off:
        # Off the line but not (yet) rebuilding — leave the path exactly as
        # it is. Trimming against a far-away ego would collapse it to a
        # remnant during the hysteresis window.
        return

    _, ahead = _path_trim(ego_x, ego_y)

    # Extend only once the car has actually covered ground — at 100 km/h
    # that is ~9 extends/s rather than 60.
    if _path_last_xy is None:
        _path_last_xy = (ego_x, ego_y)
    moved = math.dist((ego_x, ego_y), _path_last_xy)
    if moved >= PATH_STEP_M or ahead < PATH_AHEAD_M * 0.5:
        _path_last_xy = (ego_x, ego_y)
        deficit = PATH_AHEAD_M - ahead
        if deficit > 0:
            _path_extend(deficit,
                         max_steps=PATH_MAX_EXTENDS_PER_CALL
                         + int(deficit / PATH_STEP_M),
                         outward_bias=outward_bias)


def is_on_route(ego_x, ego_y, tolerance_m=80.0):
    """Check whether ego is within tolerance_m of the route (cell-based, cheap)."""
    if not _route_cells:
        return True
    cs = ROUTE_CELL_SIZE
    ego_cx = int(ego_x // cs)
    ego_cy = int(ego_y // cs)
    tol = int(tolerance_m / cs) + 1
    for dx in range(-tol, tol + 1):
        for dy in range(-tol, tol + 1):
            if (ego_cx + dx, ego_cy + dy) in _route_cells:
                return True
    return False


def compute_route_length(route_xy):
    total = 0.0
    for i in range(len(route_xy) - 1):
        dx = route_xy[i + 1][0] - route_xy[i][0]
        dy = route_xy[i + 1][1] - route_xy[i][1]
        total += math.sqrt(dx * dx + dy * dy)
    return total


def _dist2(ax, ay, bx, by):
    dx = ax - bx
    dy = ay - by
    return dx * dx + dy * dy


def pick_distant_destination(ego_x, ego_y, ego_yaw_deg=None):
    """Find the farthest road-network point in the ego's forward direction.

    Scans all polyline endpoints, rejects anything behind the ego
    (dot < 0), and picks the one that maximises distance * alignment.

    Returns (dest_x, dest_y) or None.
    """
    if not _road_polylines:
        return None

    fwd_x, fwd_y = 0.0, 0.0
    has_yaw = ego_yaw_deg is not None
    if has_yaw:
        yaw_rad = math.radians(ego_yaw_deg)
        fwd_x = math.cos(yaw_rad)
        fwd_y = math.sin(yaw_rad)

    best = None
    best_score = -float("inf")
    for poly in _road_polylines:
        for px, py in (poly[0], poly[-1]):
            d2 = _dist2(ego_x, ego_y, px, py)
            if d2 < 1.0:
                continue
            dist = math.sqrt(d2)
            if has_yaw:
                dx = (px - ego_x) / dist
                dy = (py - ego_y) / dist
                dot = fwd_x * dx + fwd_y * dy
                if dot < 0.0:
                    continue
                score = dist * dot
            else:
                score = dist
            if score > best_score:
                best_score = score
                best = (px, py)
    return best


def generate_cosmetic_route(ego_x, ego_y, target_length_m=7500,
                            ego_yaw_deg=None):
    """Build a plausible-looking route by greedily chaining cached polylines.

    Tracks visited grid cells so the route never doubles back through
    areas it has already passed through.  When *ego_yaw_deg* is provided
    the initial segment is oriented to match the vehicle's heading, and
    subsequent polylines that would require a U-turn are rejected.

    Returns (route_xy, start_xy, end_xy).  Purely cosmetic — follows real
    road geometry but is not a navigable path.
    """
    if not _road_polylines:
        return [], None, None

    CELL = 20.0
    UTURN_DOT = -0.3

    def _cell(x, y):
        return (int(x // CELL), int(y // CELL))

    # Step 1: find the closest point on ANY polyline.
    best_idx = -1
    best_pt = -1
    best_d2 = float("inf")
    for i, poly in enumerate(_road_polylines):
        for j, (px, py) in enumerate(poly):
            d2 = _dist2(ego_x, ego_y, px, py)
            if d2 < best_d2:
                best_d2 = d2
                best_idx = i
                best_pt = j

    if best_idx < 0:
        return [], None, None

    # Step 2: orient the initial segment so the route starts in the
    # ego's forward direction.
    poly = _road_polylines[best_idx]
    if ego_yaw_deg is not None:
        yaw_rad = math.radians(ego_yaw_deg)
        fwd_x = math.cos(yaw_rad)
        fwd_y = math.sin(yaw_rad)

        fwd_seg = poly[best_pt:]
        bwd_seg = poly[:best_pt + 1][::-1]

        def _seg_dot(seg):
            if len(seg) < 2:
                return -999.0
            sx = seg[-1][0] - seg[0][0]
            sy = seg[-1][1] - seg[0][1]
            return fwd_x * sx + fwd_y * sy

        if _seg_dot(fwd_seg) >= _seg_dot(bwd_seg):
            route = list(fwd_seg)
        else:
            route = list(bwd_seg)
        if len(route) < 2:
            route = list(poly)
    else:
        route = list(poly[best_pt:])
        if len(route) < 2:
            route = list(poly)

    visited = {best_idx}
    cells = set(_cell(px, py) for px, py in route)
    total_len = compute_route_length(route)
    cx, cy = route[-1]
    gap_threshold = 200.0 * 200.0

    # Step 3: greedily chain by nearest endpoint, skipping polylines
    # that overlap with already-visited areas or would U-turn.
    while total_len < target_length_m:
        trail = _trailing_dir(route)

        candidates = []
        for i, poly_c in enumerate(_road_polylines):
            if i in visited:
                continue
            d_first = _dist2(cx, cy, poly_c[0][0], poly_c[0][1])
            d_last = _dist2(cx, cy, poly_c[-1][0], poly_c[-1][1])
            if d_first <= d_last:
                near_dist = d_first
                flip = False
                far_x, far_y = poly_c[-1]
                near_x, near_y = poly_c[0]
            else:
                near_dist = d_last
                flip = True
                far_x, far_y = poly_c[0]
                near_x, near_y = poly_c[-1]

            if near_dist > gap_threshold:
                continue

            if ego_yaw_deg is not None and trail is not None:
                seg_dx = far_x - near_x
                seg_dy = far_y - near_y
                seg_len = math.sqrt(seg_dx * seg_dx + seg_dy * seg_dy)
                if seg_len > 0.1:
                    dot = trail[0] * (seg_dx / seg_len) + trail[1] * (seg_dy / seg_len)
                    if dot < UTURN_DOT:
                        continue

            candidates.append((near_dist, i, flip))
        candidates.sort()

        picked = False
        for dist, idx, flip in candidates:
            if dist > gap_threshold:
                break
            seg = _road_polylines[idx]
            overlap = sum(1 for px, py in seg if _cell(px, py) in cells)
            if overlap > len(seg) * 0.3:
                visited.add(idx)
                continue

            visited.add(idx)
            if flip:
                seg = seg[::-1]
            for px, py in seg:
                if route:
                    dx = px - route[-1][0]
                    dy = py - route[-1][1]
                    total_len += math.sqrt(dx * dx + dy * dy)
                route.append((px, py))
                cells.add(_cell(px, py))
            cx, cy = route[-1]
            picked = True
            break

        if not picked:
            break

    if len(route) < 2:
        return [], None, None
    return route, route[0], route[-1]


def _trailing_dir(route, lookback=10):
    """Unit direction vector of the route's trailing segment."""
    if len(route) < 2:
        return None
    j = max(0, len(route) - lookback)
    dx = route[-1][0] - route[j][0]
    dy = route[-1][1] - route[j][1]
    d = math.sqrt(dx * dx + dy * dy)
    if d < 0.1:
        return None
    return (dx / d, dy / d)


def generate_route_to_destination(ego_x, ego_y, dest_x, dest_y,
                                  ego_yaw_deg=None, max_length_m=50000):
    """Build a route from ego toward *dest* by biasing greedy chaining.

    Same overlap / cell-dedup logic as generate_cosmetic_route, but at
    each step the candidate whose far endpoint is closest to the
    destination is preferred over the nearest-to-cursor.

    When *ego_yaw_deg* is provided the initial segment is oriented to
    match the vehicle's heading, and subsequent polylines are rejected
    if they would require a U-turn relative to the route's trailing
    direction (dot product < -0.3 ≈ >107°).

    Returns (route_xy, start_xy, end_xy).
    """
    if not _road_polylines:
        return [], None, None

    CELL = 20.0
    UTURN_DOT = -0.3

    def _cell(x, y):
        return (int(x // CELL), int(y // CELL))

    # Step 1: find the closest point on ANY polyline (same as cosmetic).
    best_idx = -1
    best_pt = -1
    best_d2 = float("inf")
    for i, poly in enumerate(_road_polylines):
        for j, (px, py) in enumerate(poly):
            d2 = _dist2(ego_x, ego_y, px, py)
            if d2 < best_d2:
                best_d2 = d2
                best_idx = i
                best_pt = j

    if best_idx < 0:
        return [], None, None

    # Step 2: orient the initial segment so the route starts in the
    # ego's forward direction, not backwards.
    poly = _road_polylines[best_idx]
    if ego_yaw_deg is not None:
        yaw_rad = math.radians(ego_yaw_deg)
        fwd_x = math.cos(yaw_rad)
        fwd_y = math.sin(yaw_rad)

        fwd_seg = poly[best_pt:]
        bwd_seg = poly[:best_pt + 1][::-1]

        def _seg_dot(seg):
            if len(seg) < 2:
                return -999.0
            sx = seg[-1][0] - seg[0][0]
            sy = seg[-1][1] - seg[0][1]
            return fwd_x * sx + fwd_y * sy

        if _seg_dot(fwd_seg) >= _seg_dot(bwd_seg):
            route = list(fwd_seg)
        else:
            route = list(bwd_seg)
        if len(route) < 2:
            route = list(poly)
    else:
        route = list(poly[best_pt:])
        if len(route) < 2:
            route = list(poly)

    visited = {best_idx}
    cells = set(_cell(px, py) for px, py in route)
    total_len = compute_route_length(route)
    gap_threshold_sq = 200.0 * 200.0
    dest_threshold_sq = 100.0 * 100.0

    def _chain(dst_x, dst_y, overlap_frac):
        """Greedily chain toward (dst_x, dst_y) until the length target is
        met, the destination is reached, or no candidate survives. Returns
        the reason it stopped."""
        nonlocal total_len
        while total_len < max_length_m:
            cx, cy = route[-1]
            if _dist2(cx, cy, dst_x, dst_y) < dest_threshold_sq:
                return "dest"

            trail = _trailing_dir(route)

            candidates = []
            for i, poly_c in enumerate(_road_polylines):
                if i in visited:
                    continue
                d_first = _dist2(cx, cy, poly_c[0][0], poly_c[0][1])
                d_last = _dist2(cx, cy, poly_c[-1][0], poly_c[-1][1])
                if d_first <= d_last:
                    near_dist_sq = d_first
                    flip = False
                    far_x, far_y = poly_c[-1]
                    near_x, near_y = poly_c[0]
                else:
                    near_dist_sq = d_last
                    flip = True
                    far_x, far_y = poly_c[0]
                    near_x, near_y = poly_c[-1]

                if near_dist_sq > gap_threshold_sq:
                    continue

                # Reject candidates whose direction is a U-turn relative to
                # the route's trailing direction.
                if trail is not None:
                    seg_dx = far_x - near_x
                    seg_dy = far_y - near_y
                    seg_len = math.sqrt(seg_dx * seg_dx + seg_dy * seg_dy)
                    if seg_len > 0.1:
                        dot = (trail[0] * (seg_dx / seg_len)
                               + trail[1] * (seg_dy / seg_len))
                        if dot < UTURN_DOT:
                            continue

                dest_dist_sq = _dist2(far_x, far_y, dst_x, dst_y)
                candidates.append((dest_dist_sq, near_dist_sq, i, flip))

            candidates.sort()

            picked = False
            for _dd, _nd, idx, flip in candidates:
                seg = _road_polylines[idx]
                overlap = sum(1 for px, py in seg if _cell(px, py) in cells)
                if overlap > len(seg) * overlap_frac:
                    visited.add(idx)
                    continue

                visited.add(idx)
                if flip:
                    seg = seg[::-1]
                for px, py in seg:
                    dx = px - route[-1][0]
                    dy = py - route[-1][1]
                    total_len += math.sqrt(dx * dx + dy * dy)
                    route.append((px, py))
                    cells.add(_cell(px, py))
                picked = True
                break

            if not picked:
                return "dead_end"
        return "length"

    # Step 3: chain toward the destination, then keep going.
    #
    # Left to itself the chain almost never honours max_length_m: it stops
    # 100 m from the destination, or dead-ends because every overlap
    # rejection ALSO bans that polyline permanently (visited.add) until the
    # local pool is exhausted. Measured on Town11 that produced 2.9-21.7 km
    # for a 25 km request. So when we come up short we re-target from the
    # current cursor and continue, escalating how much overlap we tolerate.
    # Escalation order matters: clearing `visited` while the overlap
    # threshold is still 0.3 is a no-op, because everything re-rejects.
    t0 = time.monotonic()
    reason = _chain(dest_x, dest_y, 0.3)
    stalls = 0
    overlap_steps = [0.6, 1.01]
    visited_cleared = False
    for attempt in range(ROUTE_MAX_RETARGETS):
        if total_len >= max_length_m or reason == "length":
            break
        if time.monotonic() - t0 > ROUTE_BUILD_BUDGET_S:
            break

        before = total_len
        # Escalate ONLY on a dead end. Measured: relaxing the overlap ban
        # on every retarget is actively worse (3/8 and 2/8 vs 7/8 at
        # target) — a relaxed chain immediately re-appends overlapping
        # polylines, gains almost nothing, and trips the stall break.
        escalated = False
        if reason == "dead_end":
            if overlap_steps:
                overlap_frac = overlap_steps.pop(0)
                escalated = True
            elif not visited_cleared:
                # Overlap is fully relaxed and it is STILL stuck, which
                # means `visited` is what's blocking: everything reachable
                # has already been banned. Forget the ban list (keeping the
                # last few so the chain can't instantly re-append the
                # polyline it stands on and double straight back). The
                # route is never drawn — only its length and corridor are
                # used — so revisiting roads is harmless here.
                overlap_frac = 1.01
                keep = set(list(visited)[-3:])
                visited.clear()
                visited.update(keep)
                visited_cleared = True
                escalated = True
            else:
                overlap_frac = 1.01
        else:
            overlap_frac = 0.3

        # Re-target along the TRAILING direction, never with yaw=None — a
        # None yaw picks the globally farthest endpoint with no forward
        # cone, which shows up as a U-turn in the drawn line.
        trail = _trailing_dir(route)
        trail_yaw = (math.degrees(math.atan2(trail[1], trail[0]))
                     if trail else None)
        nxt = pick_distant_destination(route[-1][0], route[-1][1],
                                       ego_yaw_deg=trail_yaw)
        if nxt is None:
            break
        reason = _chain(nxt[0], nxt[1], overlap_frac)

        # Only a NON-escalating retarget counts as a stall. Otherwise the
        # two-strike break fires while the ladder is still climbing and we
        # never reach the rung that actually unblocks it (clearing
        # `visited`) — measured as 12/24 routes reaching target instead of
        # 23/24.
        if total_len - before < ROUTE_STALL_GAIN_M and not escalated:
            stalls += 1
            if stalls >= 2:
                break
        elif total_len - before >= ROUTE_STALL_GAIN_M:
            stalls = 0

    # The length check sits at the top of the loop, so the last polyline can
    # overshoot by kilometres (Town11's longest is 10.9 km). Trim so the
    # ETA derived from this length is honest.
    if total_len > max_length_m and len(route) >= 2:
        route = _trim_route_to(route, max_length_m)

    if len(route) < 2:
        return [], None, None
    return route, route[0], route[-1]


def generate_lane_route(carla_map, ego_loc, ego_yaw_deg, target_length_m,
                        seed=1107, step_m=5.0, outward_bias=0.0):
    """Build a cosmetic route by walking the CARLA LANE GRAPH — the reliable
    way to get a route of a requested length.

    `generate_route_to_destination` chains precomputed polylines by endpoint
    proximity, which has no real connectivity model: every overlap rejection
    permanently bans a polyline, so on Town11 it reaches a 25 km target only
    about 60% of the time even with retargeting (measured), and otherwise
    stalls at 2-13 km. Walking `wp.next()` instead follows actual lane
    successors, takes a random branch at junctions, and only ever stops at a
    true map edge — so it hits the target essentially always.

    Hitting the LENGTH was never the problem, though: a 25 km random walk on
    Town11 lands only 3-6 km from where it started, folding back through the
    same few blocks. `outward_bias` is what makes it go somewhere. It
    defaults to inert (see _choose_branch).

    Falls back to returning what it managed; the caller should fall back to
    the polyline chainer if this returns too little (e.g. no CARLA map).
    Returns (route_xy, start_xy, end_xy).
    """
    if carla_map is None:
        return [], None, None
    _path_seed_rng(seed)
    try:
        wp = carla_map.get_waypoint(ego_loc, project_to_road=True,
                                    lane_type=carla.LaneType.Driving)
    except Exception:
        wp = None
    if wp is None:
        return [], None, None

    loc = wp.transform.location
    route = [(loc.x, loc.y)]
    roads = [(wp.road_id, wp.lane_id)]
    origin_xy = (loc.x, loc.y)      # fixed for the whole build
    total = 0.0
    max_steps = int(target_length_m / step_m) + 64
    no_reenter = max(1, int(PATH_NO_REENTER_M / step_m))
    t0 = time.monotonic()

    for _ in range(max_steps):
        if total >= target_length_m:
            break
        if time.monotonic() - t0 > ROUTE_BUILD_BUDGET_S:
            break
        recent = set(roads[-no_reenter:])
        try:
            cands = list(wp.next(step_m) or [])
        except Exception:
            cands = []
        if not cands:
            break
        # Same chooser as the drawn nav line — see _choose_branch. This used
        # to be a near-verbatim copy of _path_next_wp's body, which is how
        # the line and the route were able to disagree.
        nxt = _choose_branch(wp, cands, recent, _path_rng,
                             origin_xy=origin_xy,
                             outward_bias=outward_bias)
        if nxt is None:
            break
        nloc = nxt.transform.location
        total += math.hypot(nloc.x - route[-1][0], nloc.y - route[-1][1])
        route.append((nloc.x, nloc.y))
        roads.append((nxt.road_id, nxt.lane_id))
        wp = nxt

    if len(route) < 2:
        return [], None, None
    if total > target_length_m:
        route = _trim_route_to(route, target_length_m)
    return route, route[0], route[-1]


def _trim_route_to(route, target_len):
    """Cut *route* at exactly target_len, interpolating the final point."""
    acc = 0.0
    for i in range(1, len(route)):
        ax, ay = route[i - 1]
        bx, by = route[i]
        seg = math.hypot(bx - ax, by - ay)
        if acc + seg >= target_len:
            t = (target_len - acc) / seg if seg > 1e-9 else 0.0
            return route[:i] + [(ax + (bx - ax) * t, ay + (by - ay) * t)]
        acc += seg
    return route


def draw(display, ego_x, ego_y, ego_yaw_deg, width, height):
    """Render the minimap HUD overlay at the top-right corner.

    ONE view: heading-up, ego-centred, MINIMAP_RADIUS_M to the panel edge.

    Draws the road network, then exactly ONE blue line: the cosmetic route
    if one is installed (nvla_02), otherwise the forward nav path if one is
    being walked (nvla_01, BASELINE), otherwise nothing. See the block
    comment at the line itself for why it is one and not both.

    No-op until precompute() has run — there is no map to draw on.

    Signature is 6-positional and must stay that way: baseline_drive.py and
    both NVLA handlers call it directly.

    No-op while DOCKED — hud_cluster renders the panel via render() instead.
    """
    if DOCKED:
        return
    surf = render(ego_x, ego_y, ego_yaw_deg)
    if surf is not None:
        display.blit(surf, (width - surf.get_width() - MINIMAP_MARGIN_PX,
                            MINIMAP_MARGIN_PX))


def render(ego_x, ego_y, ego_yaw_deg, border=True):
    """Render the minimap panel and return its (reused) SRCALPHA surface,
    or None before precompute(). Positioning is the caller's job: draw()
    blits it top-right, hud_cluster docks it bottom-left. border=False
    omits the rectangular outline (hud_cluster draws its own frame)."""
    if not _road_polylines:
        return None

    size = MINIMAP_SIZE_PX
    half = size / 2.0
    radius = MINIMAP_RADIUS_M
    scale = half / radius

    global _minimap_surface
    if _minimap_surface is None or _minimap_surface.get_size() != (size, size):
        _minimap_surface = pygame.Surface((size, size), pygame.SRCALPHA)

    surf = _minimap_surface
    surf.fill(BG_COLOR)

    yaw_rad = math.radians(ego_yaw_deg - 90)
    cos_neg = math.cos(-yaw_rad)
    sin_neg = math.sin(-yaw_rad)

    def w2s(wx, wy):
        dx = wx - ego_x
        dy = wy - ego_y
        rx = dx * cos_neg - dy * sin_neg
        ry = dx * sin_neg + dy * cos_neg
        return (int(-rx * scale + half), int(-ry * scale + half))

    # Road network, culled against the PRECOMPUTED bboxes (recomputing
    # min/max over 144k points every frame cost 6.26 ms; this is 0.12 ms).
    cull_r = radius * 1.42
    cull_xlo = ego_x - cull_r
    cull_xhi = ego_x + cull_r
    cull_ylo = ego_y - cull_r
    cull_yhi = ego_y + cull_r

    for i, polyline in enumerate(_road_polylines):
        if i < len(_polyline_bboxes):
            bx0, by0, bx1, by1 = _polyline_bboxes[i]
            if bx1 < cull_xlo or bx0 > cull_xhi:
                continue
            if by1 < cull_ylo or by0 > cull_yhi:
                continue
        pts = [w2s(wx, wy) for wx, wy in polyline]
        if len(pts) >= 2:
            pygame.draw.lines(surf, ROAD_COLOR, False, pts, ROAD_WIDTH_PX)

    # ── The blue line ────────────────────────────────────────────────────
    # TWO sources, and which one is drawn is decided by whether a cosmetic
    # route has been installed:
    #
    #   route set  (nvla_02) -> draw the ROUTE. It is the planned line to a
    #       destination, so it must be what the participant sees: the car
    #       drifting off it and the map visibly recalculating is the whole
    #       point of the event. Drawn from _route_progress_idx forward, which
    #       tracks the ego while on-route and DELIBERATELY stalls where the
    #       car left the route — that stall is what makes going off-route
    #       legible, and the reroute then snaps the line back.
    #   no route (nvla_01, BASELINE) -> draw the forward WALKER path, which
    #       is a line to nowhere in particular, just so the drive doesn't
    #       feel aimless.
    #
    # Never both: two blue lines disagreeing on the same panel is worse than
    # either alone. (2026-08-06: nvla_02 used to draw the walker too — it
    # looked identical to nvla_01 and no rerouting was visible.)
    if len(_route_polyline) >= 2 and _route_arcs:
        # Window by ARC so a 25 km route costs the same to draw as a 500 m
        # one — at 5 m sampling the panel needs ~80 points, not ~5000.
        i0 = min(_route_progress_idx, len(_route_polyline) - 1)
        arc0 = _route_arcs[i0]
        i1 = i0
        limit = arc0 + ROUTE_DRAW_AHEAD_M
        while i1 + 1 < len(_route_arcs) and _route_arcs[i1 + 1] <= limit:
            i1 += 1
        if i1 > i0:
            pts = [w2s(wx, wy) for wx, wy in _route_polyline[i0:i1 + 1]]
            pygame.draw.lines(surf, ROUTE_COLOR, False, pts, ROUTE_WIDTH_PX)
    elif len(_path_polyline) >= 2:
        # The walk keeps PATH_BEHIND_M of tail (it is what makes the
        # nearest-point deviation test stable while the car moves along the
        # line), but drawing that tail puts a blue streak behind the arrow on
        # a panel whose whole job is "where you are going". Clipped here
        # rather than trimmed in _path_trim, so the walker's own bookkeeping
        # is untouched.
        head, _ = _path_nearest(ego_x, ego_y)
        ahead = _path_polyline[head + 1:]
        if ahead:
            # Start at the ego itself so the line emanates from the arrow
            # instead of from the nearest sample up to PATH_STEP_M away.
            pts = [w2s(ego_x, ego_y)] + [w2s(wx, wy) for wx, wy in ahead]
            if len(pts) >= 2:
                pygame.draw.lines(surf, ROUTE_COLOR, False, pts,
                                  ROUTE_WIDTH_PX)

    if _parking_marker is not None:
        px, py = w2s(_parking_marker[0], _parking_marker[1])
        if -20 <= px <= size + 20 and -20 <= py <= size + 20:
            pygame.draw.circle(surf, (20, 120, 80), (px, py), 12)
            pygame.draw.circle(surf, (120, 255, 180), (px, py), 12, 3)
            marker_font = _font_cache.get(14)
            if marker_font is None:
                marker_font = pygame.font.SysFont("monospace", 14, bold=True)
                _font_cache[14] = marker_font
            label = marker_font.render("P", True, (240, 255, 240))
            surf.blit(label, label.get_rect(center=(px, py)))

    ecx = int(half)
    ecy = int(half)
    tip = (ecx, ecy - MM_EGO_TIP_PX)
    bl = (ecx - MM_EGO_BASE_PX, ecy + MM_EGO_BASE_PX)
    br = (ecx + MM_EGO_BASE_PX, ecy + MM_EGO_BASE_PX)
    pygame.draw.polygon(surf, MM_EGO_FILL, [tip, bl, br])
    pygame.draw.polygon(surf, MM_EGO_OUTLINE, [tip, bl, br], 1)

    if _active_turn is not None:
        _draw_centered_text(surf, _turn_label(_active_turn), TURN_COLOR,
                            size - TURN_FONT_PX - 5, TURN_FONT_PX, size)

    if border:
        pygame.draw.rect(surf, BORDER_COLOR, surf.get_rect(), BORDER_WIDTH_PX)
    return surf


def draw_eta(display, text, width, height):
    """Small ETA strip directly under the minimap panel, right-aligned with
    it. No-op for empty text, or while DOCKED (no corner panel to sit under)."""
    if not text or DOCKED:
        return
    font = _font_for(ETA_FONT_PX)
    txt = font.render(text, True, ETA_COLOR)
    shadow = font.render(text, True, TURN_TEXT_SHADOW)

    box_w = MINIMAP_SIZE_PX
    box_h = txt.get_height() + ETA_PAD_Y_PX * 2
    box = pygame.Surface((box_w, box_h), pygame.SRCALPHA)
    box.fill(ETA_BG)
    x = (box_w - txt.get_width()) // 2
    box.blit(shadow, (x + 1, ETA_PAD_Y_PX + 1))
    box.blit(txt, (x, ETA_PAD_Y_PX))
    pygame.draw.rect(box, ETA_BORDER, box.get_rect(), BORDER_WIDTH_PX)

    display.blit(box, (width - box_w - MINIMAP_MARGIN_PX,
                       MINIMAP_MARGIN_PX + MINIMAP_SIZE_PX + ETA_GAP_PX))


# ── Standalone inspection mode ────────────────────────────────────────────────

def _build_speed_limit_map(world):
    """Build road_id -> speed_limit (km/h) from traffic sign actors."""
    signs = list(world.get_actors().filter("traffic.speed_limit.*"))
    if not signs:
        return {}
    carla_map = world.get_map()
    road_speed = {}
    for sign in signs:
        try:
            limit = int(sign.type_id.rsplit(".", 1)[-1])
        except ValueError:
            continue
        loc = sign.get_location()
        wp = carla_map.get_waypoint(loc, project_to_road=True)
        if wp is not None:
            road_speed[wp.road_id] = limit
    return road_speed


SPEED_COLORS = {
    30: (220, 80, 80),
    60: (220, 200, 60),
    90: (60, 200, 100),
}
SPEED_COLOR_DEFAULT = (180, 190, 200)


def _inspect(host, port, rebuild=False):
    """Open a pannable/zoomable window showing the full precomputed road
    network.  Controls:
        Scroll wheel    — zoom in/out
        Click + drag    — pan
        R               — reset view to fit-all
        S               — toggle speed-limit coloring
        Esc / Q         — quit
    Coordinate readout under cursor is shown at the bottom of the window.
    """
    import sys
    sys.path.insert(0, __file__.rsplit("common", 1)[0])
    from common.world import connect

    print(f"[inspect] connecting to CARLA at {host}:{port} ...")
    client, world = connect(host=host, port=port)
    map_name = world.get_map().name
    print(f"[inspect] map: {map_name}")

    n_seg = precompute(world, rebuild=rebuild)
    src = "rebuilt" if rebuild else ("cache" if os.path.exists(_cache_path(world.get_map().name)) else "computed")
    print(f"[inspect] {src}: {n_seg} road segments, {sum(len(p) for p in _road_polylines)} points")

    # Speed limit map (road_id -> km/h).
    road_speed = _build_speed_limit_map(world)
    from collections import Counter
    speed_dist = Counter(road_speed.values())
    print(f"[inspect] speed limits: {dict(sorted(speed_dist.items()))} "
          f"({len(road_speed)} roads mapped)")

    # Pre-resolve per-polyline speed color.
    poly_speed_colors = []
    for i, _poly in enumerate(_road_polylines):
        rid = _polyline_road_ids[i] if i < len(_polyline_road_ids) else -1
        limit = road_speed.get(rid, 0)
        poly_speed_colors.append(SPEED_COLORS.get(limit, SPEED_COLOR_DEFAULT))

    # Gather spawn points.
    spawn_points = world.get_map().get_spawn_points()
    spawn_locs = [(sp.location.x, sp.location.y) for sp in spawn_points]
    print(f"[inspect] {len(spawn_locs)} spawn points")

    if not _road_polylines:
        print("[inspect] no road data — nothing to draw.")
        return

    # Compute world bounds.
    all_x = [p[0] for poly in _road_polylines for p in poly]
    all_y = [p[1] for poly in _road_polylines for p in poly]
    wx_min, wx_max = min(all_x), max(all_x)
    wy_min, wy_max = min(all_y), max(all_y)
    wx_span = max(wx_max - wx_min, 1.0)
    wy_span = max(wy_max - wy_min, 1.0)
    wcx = (wx_min + wx_max) / 2.0
    wcy = (wy_min + wy_max) / 2.0

    WIN_W, WIN_H = 900, 700
    INFO_BAR_H = 24

    pygame.init()
    screen = pygame.display.set_mode((WIN_W, WIN_H))
    pygame.display.set_caption(f"Minimap Inspector — {map_name}")
    clock = pygame.time.Clock()
    info_font = pygame.font.SysFont("monospace", 14)

    # View state: center in world coords + meters-per-pixel.
    view_cx = wcx
    view_cy = wcy
    draw_h = WIN_H - INFO_BAR_H
    mpp = max(wx_span / WIN_W, wy_span / draw_h) * 1.1  # fit with 10% margin

    def reset_view():
        nonlocal view_cx, view_cy, mpp
        view_cx = wcx
        view_cy = wcy
        mpp = max(wx_span / WIN_W, wy_span / draw_h) * 1.1

    def world_to_screen(wx, wy):
        sx = (wx - view_cx) / mpp + WIN_W / 2.0
        sy = (wy - view_cy) / mpp + draw_h / 2.0
        return sx, sy

    def screen_to_world(sx, sy):
        wx = (sx - WIN_W / 2.0) * mpp + view_cx
        wy = (sy - draw_h / 2.0) * mpp + view_cy
        return wx, wy

    BG = (15, 18, 25)
    ROAD = (180, 190, 200)
    SPAWN_COLOR = (255, 140, 40)
    SPAWN_ACTIVE_COLOR = (60, 140, 255)
    SPAWN_RADIUS = 4
    INFO_BG = (25, 30, 40)
    INFO_FG = (160, 200, 220)
    GRID_COLOR = (35, 40, 50)

    show_speed_limits = False

    dragging = False
    drag_start_screen = (0, 0)
    drag_start_view = (view_cx, view_cy)

    running = True
    while running:
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif ev.type == pygame.KEYDOWN:
                if ev.key in (pygame.K_ESCAPE, pygame.K_q):
                    running = False
                elif ev.key == pygame.K_r:
                    reset_view()
                elif ev.key == pygame.K_s:
                    show_speed_limits = not show_speed_limits
            elif ev.type == pygame.MOUSEBUTTONDOWN:
                if ev.button == 1:
                    dragging = True
                    drag_start_screen = ev.pos
                    drag_start_view = (view_cx, view_cy)
                elif ev.button == 4:  # scroll up — zoom in
                    mpp *= 0.85
                elif ev.button == 5:  # scroll down — zoom out
                    mpp *= 1.18
            elif ev.type == pygame.MOUSEBUTTONUP:
                if ev.button == 1:
                    dragging = False
            elif ev.type == pygame.MOUSEMOTION:
                if dragging:
                    dx_px = ev.pos[0] - drag_start_screen[0]
                    dy_px = ev.pos[1] - drag_start_screen[1]
                    view_cx = drag_start_view[0] - dx_px * mpp
                    view_cy = drag_start_view[1] - dy_px * mpp

        screen.fill(BG)

        # Grid lines.
        grid_step = 10.0
        while grid_step / mpp < 40:
            grid_step *= 5
        left_wx, top_wy = screen_to_world(0, 0)
        right_wx, bot_wy = screen_to_world(WIN_W, draw_h)
        gx = math.floor(left_wx / grid_step) * grid_step
        while gx <= right_wx:
            sx, _ = world_to_screen(gx, 0)
            sx_i = int(sx)
            if 0 <= sx_i < WIN_W:
                pygame.draw.line(screen, GRID_COLOR, (sx_i, 0), (sx_i, draw_h))
            gx += grid_step
        gy = math.floor(top_wy / grid_step) * grid_step
        while gy <= bot_wy:
            _, sy = world_to_screen(0, gy)
            sy_i = int(sy)
            if 0 <= sy_i < draw_h:
                pygame.draw.line(screen, GRID_COLOR, (0, sy_i), (WIN_W, sy_i))
            gy += grid_step

        # Draw roads (north-up, no rotation — pure inspection view).
        for pi, polyline in enumerate(_road_polylines):
            pts = []
            for wx, wy in polyline:
                sx, sy = world_to_screen(wx, wy)
                pts.append((int(sx), int(sy)))
            if len(pts) >= 2:
                color = poly_speed_colors[pi] if show_speed_limits else ROAD
                lw = 2 if show_speed_limits else 1
                pygame.draw.lines(screen, color, False, pts, lw)

        # Speed-limit legend (top-left when active).
        if show_speed_limits:
            ly = 10
            for limit in sorted(SPEED_COLORS):
                lc = SPEED_COLORS[limit]
                pygame.draw.rect(screen, lc, (10, ly, 14, 14))
                lbl = info_font.render(f" {limit} km/h", True, INFO_FG)
                screen.blit(lbl, (28, ly))
                ly += 20
            lbl_unk = info_font.render(" unknown", True, INFO_FG)
            pygame.draw.rect(screen, SPEED_COLOR_DEFAULT, (10, ly, 14, 14))
            screen.blit(lbl_unk, (28, ly))

        # Draw spawn points (first = NVLA active spawn in blue, rest orange).
        for idx, (spx, spy) in enumerate(spawn_locs):
            sx, sy = world_to_screen(spx, spy)
            si = (int(sx), int(sy))
            if 0 <= si[0] < WIN_W and 0 <= si[1] < draw_h:
                color = SPAWN_ACTIVE_COLOR if idx == 0 else SPAWN_COLOR
                r = SPAWN_RADIUS + 2 if idx == 0 else SPAWN_RADIUS
                pygame.draw.circle(screen, color, si, r)

        # Info bar.
        speed_tag = "  [S] speeds: ON" if show_speed_limits else "  [S] speeds"
        pygame.draw.rect(screen, INFO_BG, (0, draw_h, WIN_W, INFO_BAR_H))
        mx, my = pygame.mouse.get_pos()
        if my < draw_h:
            wmx, wmy = screen_to_world(mx, my)
            info_text = (
                f"world: ({wmx:.1f}, {wmy:.1f})   "
                f"zoom: {1.0/mpp:.1f} px/m   "
                f"segments: {n_seg}"
                f"{speed_tag}   "
                f"[scroll] zoom  [drag] pan  [R] reset  [Esc] quit"
            )
        else:
            info_text = (
                f"segments: {n_seg}"
                f"{speed_tag}   "
                f"[scroll] zoom  [drag] pan  [R] reset  [Esc] quit"
            )
        info_surf = info_font.render(info_text, True, INFO_FG)
        screen.blit(info_surf, (8, draw_h + 4))

        pygame.display.flip()
        clock.tick(60)

    pygame.quit()
    print("[inspect] done.")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Minimap overlay utilities")
    parser.add_argument("--inspect", action="store_true",
                        help="Open a pan/zoom inspector for the full road network")
    parser.add_argument("--rebuild", action="store_true",
                        help="Force regeneration of the disk cache")
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()

    if args.inspect:
        _inspect(args.host, args.port, rebuild=args.rebuild)
    else:
        parser.print_help()
