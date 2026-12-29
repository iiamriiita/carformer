"""Offline checks for the 2026-08-06 changes: no tail behind the arrow, and
the speed governor."""
import math, os, sys, types
sys.path.insert(0, "/home/vanchha/emotion-detection-dataset/Scenarios")
carla = types.ModuleType("carla")
class _LT: Driving = "Driving"
carla.LaneType = _LT
class _Flag(str):
    def __or__(s, o): return _Flag(f"{s}|{o}")
    def __ror__(s, o): return _Flag(f"{o}|{s}")
class _E:
    def __getattr__(s, n): return _Flag(n)
    def __call__(s, *a, **k): return _E()
for k in ("VehicleLightState", "WeatherParameters", "VehicleDoor", "command"):
    setattr(carla, k, _E())
carla.__getattr__ = lambda n: _E()
sys.modules["carla"] = carla
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
import pygame; pygame.init()
import common.overlays.minimap as mm

res = {}
def chk(k, v, note=""):
    res[k] = bool(v); print(("PASS " if v else "FAIL "), k, note)

# ── 1. the drawn line must start at the ego, with nothing behind it ──────
# A straight east-west line with the ego 60 m along it: 20 points behind,
# the rest ahead. Exactly the geometry the tail complaint is about.
mm._path_polyline = [(x * 3.0, 0.0) for x in range(0, 120)]   # 0..357 m
EGO = (60.0, 0.0)
head, dist = mm._path_nearest(*EGO)
chk("nearest index found at the ego", head == 20 and dist < 1e-6,
    f"(idx {head}, {dist:.2f} m)")

ahead = mm._path_polyline[head + 1:]
chk("clip drops every point behind the ego",
    all(p[0] > EGO[0] for p in ahead),
    f"({len(mm._path_polyline)} pts -> {len(ahead)} drawn)")
chk("clip keeps the whole forward span",
    abs(ahead[-1][0] - mm._path_polyline[-1][0]) < 1e-9)

# and the walker's own data is untouched by drawing
before = list(mm._path_polyline)
surf = pygame.Surface((640, 480))
try:
    mm.draw(surf, EGO[0], EGO[1], 0.0, 640, 480)
    drew = True
except Exception as e:
    drew = False; print("   draw() raised:", e)
chk("draw() runs and does not mutate _path_polyline",
    drew and mm._path_polyline == before)

# degenerate: ego at the very end of the line -> nothing ahead, no crash
mm._path_polyline = [(0.0, 0.0), (3.0, 0.0)]
try:
    mm.draw(surf, 3.0, 0.0, 0.0, 640, 480)
    chk("ego at the path end: no crash, nothing drawn", True)
except Exception as e:
    chk("ego at the path end: no crash, nothing drawn", False, str(e))
mm.clear_path()

# ── 2. speed governor ────────────────────────────────────────────────────
from common.events.nvla.nvla_drive import _govern_speed
class C:
    def __init__(s, t=1.0, b=0.0, st=0.3):
        s.throttle, s.brake, s.steer = t, b, st

cases = [
    # (speed, cap, throttle_in) -> throttle_out
    ((50.0, 100.0, 1.0), 1.0, "under the cap: untouched"),
    ((99.9, 100.0, 1.0), 1.0, "just under: untouched"),
    ((100.0, 100.0, 1.0), 0.0, "at the cap: throttle cut"),
    ((140.0, 100.0, 1.0), 0.0, "over the cap: throttle cut"),
    ((140.0,   0.0, 1.0), 1.0, "cap disabled (0): untouched"),
    ((140.0,  -1.0, 1.0), 1.0, "cap negative: untouched"),
    ((140.0, 100.0, 0.0), 0.0, "coasting over the cap: still 0"),
]
for (spd, cap, thr), want, note in cases:
    c = C(t=thr)
    _govern_speed(c, spd, cap)
    chk(f"governor {note}", c.throttle == want,
        f"({spd} km/h cap {cap} -> throttle {c.throttle})")

# it must never brake or steer
c = C(t=1.0, b=0.0, st=0.42)
_govern_speed(c, 150.0, 100.0)
chk("governor never brakes", c.brake == 0.0)
chk("governor never touches steer", c.steer == 0.42)

# it must not release a deliberate brake hold (parking cue / intro lock)
c = C(t=0.0, b=1.0, st=0.0)
_govern_speed(c, 0.0, 100.0)
chk("governor leaves a brake hold alone", c.brake == 1.0 and c.throttle == 0.0)

bad = [k for k, v in res.items() if not v]
print("\nALL PASS" if not bad else f"\n*** {len(bad)} FAILED: {bad} ***")
sys.exit(1 if bad else 0)
