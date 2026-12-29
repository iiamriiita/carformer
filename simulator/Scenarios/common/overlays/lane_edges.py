"""
lane_edges.py — AR neon-blue outline on both edges of the recorded route's lane.

Renders the route from PVHA/route.json (or any quadrant's recorded waypoints),
NOT CARLA's default lane graph. The recorded route is sparse (gaps of 10–100 m
between anchors), so at startup we densify by walking the lane graph forward
from each anchor, and at every branch we pick the option whose location is
closest to the NEXT recorded anchor. The result is a chain that follows the
recorded path through junctions instead of whatever CARLA's default lane
graph defaults to.

The polyline is clipped to the upper portion of the display so it never
appears on the ego's hood / dashboard area.

Usage pattern:
    lane_edges.precompute(world, route["route"])       # once, at startup
    lane_edges.draw(display, stream, vehicle, w, h, fov)   # each frame

Map-agnostic; works for any quadrant whose route file follows the
PVHA/route.json shape.
"""

import math

import carla
import numpy as np
import pygame


# AR neon LED-cyan. Slightly more cyan than pure blue so it reads as the
# "tech / informational" hue used by automotive AR HUDs (Mercedes MBUX,
# BMW Vision iNEXT, Continental AR-HUD prototypes) rather than a painted
# stripe.
NEON_BLUE = (60, 220, 255)

# Five-layer stroke for an AR "neon tube" feel. Outer layers are wide and
# very faint (atmospheric bloom that makes the line feel like it's emitting
# light); inner layers are narrow and brighter. Total visible width ~22 px
# but the vast majority of that is low-alpha glow, so the road texture
# shows through — the line reads as floating AR rather than a solid stripe.
#
#   bloom outer  (22 px, α 22 / 255)  →  outermost atmospheric halo
#   glow outer   (14 px, α 45)        →  visible "neon tube" outer shell
#   glow mid     (7 px,  α 80)        →  coloured tube body
#   inner stroke (3 px,  α 150)       →  soft inner brightness
#   AA core      (1 px,  α 200)       →  crisp anti-aliased centre line
BLOOM_OUTER_WIDTH_PX = 22
BLOOM_OUTER_ALPHA = 22
GLOW_OUTER_WIDTH_PX = 14
GLOW_OUTER_ALPHA = 45
GLOW_MID_WIDTH_PX = 7
GLOW_MID_ALPHA = 80
INNER_STROKE_WIDTH_PX = 3
INNER_STROKE_ALPHA = 150
CORE_ALPHA = 200

# Skip drawing on the bottom of the display — that's where the ego's hood +
# dashboard sit in the front-camera image.
BOTTOM_CLIP_FRACTION = 0.40

# Densification of the recorded route. Walked once at startup; cheap per
# step (waypoint API is local to the cached OpenDRIVE map).
DENSIFY_SPACING_M = 2.0
ANCHOR_REACHED_M = 5.0
MAX_STEPS_BETWEEN_ANCHORS = 300   # safety bound: 300 * 2 m = 600 m
JUNCTION_YAW_FILTER_DEG = 90.0    # discard branches that turn back >= this

# Per-frame render window around ego, sliced from the precomputed edge list.
# 40 m ahead is a balance between "long AR navigation feel" and "stays on
# visible road"; longer than this and the projection starts to land on
# distant terrain in low-FOV camera angles, especially over crests.
RENDER_BEHIND_M = 5.5
RENDER_AHEAD_M = 40.0

# Camera-frame near-plane cutoff for the perspective projection.
MIN_FORWARD_M = 0.05


# Module-level cache for the precomputed route edges. Single-route-per-
# session is the current usage; if that ever changes, refactor to pass the
# list in explicitly.
_route_edges = []


def precompute(world, recorded_route):
    """Walk the lane graph between consecutive recorded route anchors,
    biasing each branch choice toward the next anchor. Build a list of
    (left_world_xyz, right_world_xyz) tuples — the world-space edges of
    the lane the route follows — and cache it at module level so `draw`
    can read it each frame.

    Returns the number of densified samples (useful for a startup log line).
    """
    global _route_edges
    _route_edges = []
    if not recorded_route:
        return 0

    carla_map = world.get_map()

    def to_wp(rwp):
        return carla_map.get_waypoint(
            carla.Location(rwp["x"], rwp["y"], rwp["z"]),
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )

    cur_wp = to_wp(recorded_route[0])
    if cur_wp is None:
        return 0
    fine_waypoints = [cur_wp]

    for next_anchor in recorded_route[1:]:
        target_x = next_anchor["x"]
        target_y = next_anchor["y"]
        for _ in range(MAX_STEPS_BETWEEN_ANCHORS):
            cur_loc = cur_wp.transform.location
            to_target_dx = target_x - cur_loc.x
            to_target_dy = target_y - cur_loc.y
            to_target_len = math.hypot(to_target_dx, to_target_dy)
            if to_target_len < ANCHOR_REACHED_M:
                break
            options = cur_wp.next(DENSIFY_SPACING_M)
            if not options:
                break

            # Branch selection at junctions. Old version just picked the
            # option closest to the anchor — that's unstable when two
            # options are similarly far from the anchor but point in very
            # different directions, and it lets cross-street / U-turn
            # successors creep in.
            #
            # New version:
            #   1. drop options that turn back >= JUNCTION_YAW_FILTER_DEG
            #      from the current waypoint's heading (no U-turns / no
            #      crossing-traffic branches),
            #   2. among the survivors, maximise the forward projection of
            #      the candidate movement onto the unit vector pointing at
            #      the next anchor. This rewards genuine progress toward
            #      the anchor rather than just final proximity.
            cur_yaw = cur_wp.transform.rotation.yaw
            valid = [
                o for o in options
                if abs(((o.transform.rotation.yaw - cur_yaw + 180.0) % 360.0)
                       - 180.0) < JUNCTION_YAW_FILTER_DEG
            ]
            if not valid:
                valid = options

            anchor_dir_x = to_target_dx / to_target_len
            anchor_dir_y = to_target_dy / to_target_len

            def forward_proj(opt):
                dx = opt.transform.location.x - cur_loc.x
                dy = opt.transform.location.y - cur_loc.y
                return dx * anchor_dir_x + dy * anchor_dir_y

            cur_wp = max(valid, key=forward_proj)
            fine_waypoints.append(cur_wp)

    # Convert each densified waypoint into its lane edge endpoints in world
    # coords. Done once here, never per-frame.
    edges = []
    for wp in fine_waypoints:
        tf = wp.transform
        right_vec = tf.get_right_vector()
        half = wp.lane_width / 2.0
        loc = tf.location
        left = (loc.x - right_vec.x * half,
                loc.y - right_vec.y * half,
                loc.z)
        right = (loc.x + right_vec.x * half,
                 loc.y + right_vec.y * half,
                 loc.z)
        edges.append((left, right))

    _route_edges = edges
    return len(edges)


def edge_count():
    return len(_route_edges)


_alpha_surf = None
_alpha_size = (0, 0)


def _alpha_surface(width, height):
    global _alpha_surf, _alpha_size
    if _alpha_surf is None or _alpha_size != (width, height):
        _alpha_surf = pygame.Surface((width, height), pygame.SRCALPHA)
        _alpha_size = (width, height)
    _alpha_surf.fill((0, 0, 0, 0))
    return _alpha_surf


def _project(world_pt, inv, fx, fy, cx_img, cy_img):
    cam = inv @ np.array([world_pt[0], world_pt[1], world_pt[2], 1.0])
    forward = cam[0]
    if forward <= MIN_FORWARD_M:
        return None
    u = fx * (cam[1] / forward) + cx_img
    v = fy * (-cam[2] / forward) + cy_img
    return (u, v)


def _nearest_index(edges, ego_x, ego_y):
    best = 0
    best_d2 = float("inf")
    for i, (l, r) in enumerate(edges):
        cx = (l[0] + r[0]) * 0.5
        cy = (l[1] + r[1]) * 0.5
        d2 = (cx - ego_x) ** 2 + (cy - ego_y) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best = i
    return best


# ---- Public helpers for handlers that need lateral-offset info ----------
# Added for PVHA_03 Lane Centering, but they only read the existing cache —
# no extra precompute, no per-frame CARLA RPC.

def nearest_sample(ego_x, ego_y):
    """Return (idx, left_xyz, right_xyz) of the densified sample whose
    midpoint is L2-nearest to (ego_x, ego_y). Returns None if precompute
    hasn't run / route is empty."""
    if not _route_edges:
        return None
    i = _nearest_index(_route_edges, ego_x, ego_y)
    l, r = _route_edges[i]
    return (i, l, r)


def lateral_offset_at(ego_x, ego_y, off_route_threshold_m=10.0):
    """Return (lateral_m, half_w_m, off_route) for the ego at (ego_x, ego_y).

    lateral_m  — signed perpendicular distance from the lane centerline
                 (at the nearest densified sample) to the ego. Sign
                 convention: positive = right of the route's direction of
                 travel, negative = left. The sign doesn't matter for the
                 LaneBandTracker (it absolutes the value) but is useful
                 for offline analysis of left-vs-right drift bias.
    half_w_m   — half of the recorded lane width at the nearest sample
                 (= distance from the lane centerline to either edge in
                 world coordinates).
    off_route  — True when |lateral_m| exceeds off_route_threshold_m,
                 i.e. the ego is far enough from the route that it's no
                 longer "on the recorded path" at all.

    Returns (0.0, 0.0, True) when no samples are cached yet (precompute
    not run) or when the nearest sample is degenerate (left == right)."""
    if not _route_edges:
        return (0.0, 0.0, True)
    i = _nearest_index(_route_edges, ego_x, ego_y)
    l, r = _route_edges[i]
    # Lane centerline at this sample.
    cx = (l[0] + r[0]) * 0.5
    cy = (l[1] + r[1]) * 0.5
    # Half-lane width = distance from centre to either edge.
    half_w_m = math.hypot(r[0] - cx, r[1] - cy)
    # Right-direction unit vector (centre → right edge), used to project
    # the ego's offset onto the lane-perpendicular axis.
    rx = r[0] - cx
    ry = r[1] - cy
    rlen = math.hypot(rx, ry)
    if rlen < 1e-6:
        return (0.0, half_w_m, True)
    rxn, ryn = rx / rlen, ry / rlen
    dx = ego_x - cx
    dy = ego_y - cy
    lateral_m = dx * rxn + dy * ryn
    off_route = abs(lateral_m) > off_route_threshold_m
    return (lateral_m, half_w_m, off_route)


def draw(display, stream, vehicle, width, height, fov_deg, color=NEON_BLUE):
    """Render the precomputed route edges. No-op if `precompute` hasn't run
    yet, there's no camera frame, or the visible window has no valid points.

    Splits each edge into "runs" — separate polylines broken wherever a
    point is behind the camera or in the hood-clip zone — so the rendered
    line never drags through the dashboard or wraps around the camera.

    `color` is the RGB triple used for all five stroke layers; the alpha
    values for each layer are baked-in module constants. Defaults to the
    AR-cyan NEON_BLUE used by PVHA_01 and PVHA_02. PVHA_03's
    LaneCenteringHandler passes a band-dependent colour each frame
    (green / yellow / orange / red) to give the participant immediate
    centering feedback."""
    if not _route_edges or stream.last_transform is None:
        return

    fx = width / (2 * math.tan(math.radians(fov_deg / 2)))
    fy = fx
    cx_img, cy_img = width / 2, height / 2
    inv = np.array(stream.last_transform.get_inverse_matrix())

    y_clip = height * (1.0 - BOTTOM_CLIP_FRACTION)

    ego_loc = vehicle.get_location()
    nearest = _nearest_index(_route_edges, ego_loc.x, ego_loc.y)
    behind = int(RENDER_BEHIND_M / DENSIFY_SPACING_M)
    ahead = int(RENDER_AHEAD_M / DENSIFY_SPACING_M)
    start = max(0, nearest - behind)
    end = min(len(_route_edges), nearest + ahead + 1)

    overlay = _alpha_surface(width, height)

    for edge_idx in (0, 1):  # 0 = left edge, 1 = right edge
        runs = []
        current = []
        for i in range(start, end):
            world_pt = _route_edges[i][edge_idx]
            p = _project(world_pt, inv, fx, fy, cx_img, cy_img)
            if p is None:
                if len(current) >= 2:
                    runs.append(current)
                current = []
                continue
            u, v = p
            if v > y_clip:
                # Below the hood clip line — skip and break the run.
                if len(current) >= 2:
                    runs.append(current)
                current = []
                continue
            current.append((u, v))
        if len(current) >= 2:
            runs.append(current)

        for run in runs:
            if len(run) < 2:
                continue
            # Outermost bloom — widest, almost-transparent atmospheric halo.
            pygame.draw.lines(overlay, color + (BLOOM_OUTER_ALPHA,),
                              False, run, BLOOM_OUTER_WIDTH_PX)
            # Outer glow — visible neon-tube shell.
            pygame.draw.lines(overlay, color + (GLOW_OUTER_ALPHA,),
                              False, run, GLOW_OUTER_WIDTH_PX)
            # Mid stroke — coloured tube body.
            pygame.draw.lines(overlay, color + (GLOW_MID_ALPHA,),
                              False, run, GLOW_MID_WIDTH_PX)
            # Inner stroke — soft inner brightness short of full opacity.
            pygame.draw.lines(overlay, color + (INNER_STROKE_ALPHA,),
                              False, run, INNER_STROKE_WIDTH_PX)
            # Anti-aliased bright core sits down the centre of the glow.
            pygame.draw.aalines(overlay, color + (CORE_ALPHA,),
                                False, run)

    display.blit(overlay, (0, 0))
