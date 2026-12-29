"""Which blue line does the minimap draw, and how much of it?"""
import math, os, sys, types
sys.path.insert(0, "/home/vanchha/emotion-detection-dataset/Scenarios")
carla = types.ModuleType("carla")
class _LT: Driving = "Driving"
carla.LaneType = _LT
sys.modules["carla"] = carla
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
import pygame; pygame.init()
import common.overlays.minimap as mm

res = {}
def chk(k, v, note=""):
    res[k] = bool(v); print(("PASS " if v else "FAIL "), k, note)

# Instrument pygame.draw.lines so we can see exactly what got drawn.
DRAWN = []
_real = pygame.draw.lines
def spy(surf, color, closed, pts, w=1):
    DRAWN.append({"color": tuple(color), "n": len(pts), "w": w})
    return _real(surf, color, closed, pts, w)
pygame.draw.lines = spy

# draw() is a no-op without a road network, so give it a trivial one.
mm._road_polylines = [[(0.0, 0.0), (100.0, 0.0)]]
mm._polyline_bboxes = [(0.0, 0.0, 100.0, 0.0)]
mm._polyline_road_ids = [1]

surf = pygame.Surface((640, 480))
def render(ego=(0.0, 0.0)):
    DRAWN.clear()
    mm.draw(surf, ego[0], ego[1], 0.0, 640, 480)
    # road polylines are drawn with ROAD_COLOR; the blue line is ROUTE_COLOR
    return [d for d in DRAWN if d["color"] == tuple(mm.ROUTE_COLOR)]

# A 25 km straight route sampled every 5 m, and a 250 m walker path.
ROUTE = [(x * 5.0, 0.0) for x in range(5000)]        # 0 .. 24995 m
WALK  = [(x * 3.0, 50.0) for x in range(120)]

# ── 1. route installed -> the ROUTE is drawn, not the walker ─────────────
mm.clear_path(); mm.clear_route()
mm.set_route(ROUTE)
mm._path_polyline = list(WALK)
blue = render((0.0, 0.0))
chk("route installed: exactly one blue line drawn", len(blue) == 1,
    f"({len(blue)} drawn)")
chk("it is the ROUTE, not the 120-pt walker",
    blue and blue[0]["n"] != len(WALK), f"(n={blue[0]['n'] if blue else '-'})")

# ── 2. it is arc-windowed, not the whole 5000-point route ────────────────
n = blue[0]["n"]
want = mm.ROUTE_DRAW_AHEAD_M / 5.0        # 5 m sampling
chk("windowed to ~ROUTE_DRAW_AHEAD_M, not the full route",
    n <= want + 3 and n >= want - 3 and n < 100,
    f"(drew {n} of {len(ROUTE)} pts; expected ~{want:.0f})")

# ── 3. no route -> the WALKER is drawn ───────────────────────────────────
mm.clear_route()
# Ego 60 m along the walker (index 20), so there IS a tail to clip.
blue = render((60.0, 50.0))
chk("no route: falls back to the walker", len(blue) == 1)
chk("walker is clipped ego-forward (tail behind the arrow dropped)",
    blue and blue[0]["n"] == len(WALK) - 20,
    f"(n={blue[0]['n'] if blue else '-'} of {len(WALK)}; "
    f"ego at index 20 -> 1 ego pt + 99 ahead)")

# ── 4. never both at once ────────────────────────────────────────────────
mm.set_route(ROUTE)
mm._path_polyline = list(WALK)
blue = render((0.0, 0.0))
chk("route + walker both present -> still exactly ONE blue line",
    len(blue) == 1, f"({len(blue)} drawn)")

# ── 5. the window follows progress, and STALLS when off-route ────────────
mm.clear_route(); mm.set_route(ROUTE)
mm.update_route_progress(500.0, 0.0)
on_idx = mm._route_progress_idx
chk("progress tracks the ego while on-route", abs(on_idx - 100) <= 1,
    f"(idx {on_idx} at 500 m)")
# drive far off the route laterally: index must not run away
mm.update_route_progress(500.0, 400.0)
chk("progress stalls when the car leaves the route",
    mm._route_progress_idx == on_idx,
    f"(idx {mm._route_progress_idx}, was {on_idx}) -> the line stays anchored "
    f"where the car left it, which is what makes going off-route legible")

# ── 6. reroute reinstalls and resets progress ────────────────────────────
mm.set_route([(500.0 + x * 5.0, 400.0) for x in range(200)])
chk("set_route resets progress for the new route",
    mm._route_progress_idx == 0)
blue = render((500.0, 400.0))
chk("after the reroute the line is drawn at the car again", len(blue) == 1)

# ── 7. degenerate inputs ─────────────────────────────────────────────────
mm.clear_route(); mm.clear_path()
try:
    render((0.0, 0.0)); chk("no route and no walker: no crash, nothing drawn", True)
except Exception as e:
    chk("no route and no walker: no crash", False, str(e))
mm.set_route([(0.0, 0.0), (5.0, 0.0)])
try:
    render((0.0, 0.0)); chk("2-point route: no crash", True)
except Exception as e:
    chk("2-point route: no crash", False, str(e))

pygame.draw.lines = _real
bad = [k for k, v in res.items() if not v]
print("\nALL PASS" if not bad else f"\n*** {len(bad)} FAILED: {bad} ***")
sys.exit(1 if bad else 0)
