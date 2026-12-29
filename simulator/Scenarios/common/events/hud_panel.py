"""
hud_panel.py — handler-side glue for the bottom HUD panel
(common/overlays/hud_cluster.py).

One place that turns a handler's state into the panel's modules, so every
quadrant reads the same values the same way:

  reverse_of(handler)     the shared carla.VehicleControl's reverse flag.
  automation_of(handler)  TRUE while the machine is driving — i.e.
                          handler.control_source != "manual" ("autopilot"
                          = CARLA TM in NVLA/BASELINE, "scripted" = pure-
                          pursuit in PVHA/PVLA/NVHA). Owner decision
                          (2026-11-04): the badge shows this truth in every
                          event, even where the narrative says otherwise
                          (intro brake-holds read OFF, NVLA_02's "autopilot
                          is failing" approach reads ON, PVHA_06 reads ON).
                          It flips on the real switch only — never on a
                          banner, prompt, voice line or hidden countdown.
  draw_for_overlays(...)  the PVHA/PVLA path: the event YAML's `overlays:`
                          list decides which modules exist, exactly as it
                          decided which corner widgets were drawn before.

PANEL_OVERLAYS are the YAML overlay names the panel absorbs while
hud_cluster.ENABLED; handler overlay loops skip them (see
skip_in_overlay_loop) and call draw_for_overlays once after the loop, so
AR overlays drawn in that loop (billboards, coins, lane edges) can never
paint over the panel.
"""

from common.overlays import hud_cluster, speedometer, streak_indicator
from common.overlays import coin_overlay

PANEL_OVERLAYS = frozenset({
    "speed_limit_sign", "speed_dial", "speedometer",
    "lap_counter", "streak_indicator", "coin_counter",
})

# Neon counter colours (above the tail).
LAP_RGB = (80, 220, 255)       # cyan
STREAK_RGB = (255, 70, 210)    # magenta
COIN_RGB = (255, 210, 40)      # gold

_RING_OFF = (90, 96, 108)      # red-band blink off-phase


def enabled():
    return hud_cluster.ENABLED


def skip_in_overlay_loop(ov_name):
    """True when this overlay is drawn by the panel instead of its own
    corner widget."""
    return hud_cluster.ENABLED and ov_name in PANEL_OVERLAYS


def reverse_of(handler):
    control = getattr(handler, "control", None)
    return bool(getattr(control, "reverse", False))


def map_pose_of(handler):
    """Ego pose for the docked common/overlays/minimap, or None when the
    event shows no map (the panel then closes up around the rest)."""
    if not getattr(handler, "_show_minimap", False):
        return None
    return (handler.loc.x, handler.loc.y, handler.yaw_deg)


def automation_of(handler):
    return getattr(handler, "control_source", "manual") != "manual"


def speed_ring_colour(band, sim_time_s):
    """The deceptive speedometer's band rim, re-used as the panel ring:
    green / yellow solid, red blinking at speedometer.BLINK_HZ (off-phase
    dims the ring, as the original's rim vanished against its face)."""
    rgb = speedometer.BAND_COLOURS.get(band, speedometer.BAND_COLOURS["green"])
    if band == "red" and int(sim_time_s * 2.0 * speedometer.BLINK_HZ) % 2 == 1:
        return _RING_OFF
    return rgb


def _coin_stat(handler):
    """Coins counter with the original's pickup pop (scale up and back
    over coin_overlay.POP_DURATION_S); hidden until the first coin."""
    count = int(getattr(handler, "coin_count", 0))
    elapsed = handler.sim_time_s - getattr(handler, "_last_pickup_at_s",
                                           -1e9)
    in_pop = 0.0 <= elapsed < coin_overlay.POP_DURATION_S
    if count <= 0 and not in_pop:
        return None
    scale = 1.0
    if in_pop:
        prog = elapsed / coin_overlay.POP_DURATION_S
        t = prog * 2 if prog < 0.5 else (1.0 - prog) * 2
        scale = 1.0 + (coin_overlay.POP_PEAK_SCALE - 1.0) * t
    return ("coins", count, COIN_RGB, scale)


def draw_for_overlays(handler, overlays, overlays_config,
                      default_limit_kmh=50, map_pose=None, eta_text=None):
    """Draw the panel for a handler whose widgets are listed in an event
    YAML `overlays:` list (PVHA, PVLA). Call once per frame AFTER the
    overlay loop. Values match what the corner widgets showed:

      speed_limit_sign  → limit sign, overlays_config.speed_limit_kmh
      speedometer       → DISPLAYED (deceptive) speed + band-colour ring
      speed_dial        → real speed, plain number
      lap_counter       → LAP n/N        (neon, above the tail)
      streak_indicator  → STREAK n       (hidden at 0, as before) + the
                          top-centre "Streak +N!" burst, unchanged
      coin_counter      → COINS n        (hidden until the first coin)
    """
    ovs = set(overlays)
    limit = 0
    if "speed_limit_sign" in ovs:
        limit = int(overlays_config.get("speed_limit_kmh", default_limit_kmh))

    ring = None
    speed = handler.real_speed_kmh
    if "speedometer" in ovs:
        shown = getattr(handler, "displayed_speed_kmh", None)
        if shown is not None:
            speed = shown
            ring = speed_ring_colour(getattr(handler, "band", "green"),
                                     handler.sim_time_s)

    stats = []
    if "lap_counter" in ovs:
        stats.append(("lap", f"{handler.lap_detector.current_lap}/"
                             f"{handler.laps_required}", LAP_RGB))
    if "streak_indicator" in ovs:
        n = handler.streak_tracker.streak_count
        if n > 0:
            stats.append(("streak", n, STREAK_RGB))
    if "coin_counter" in ovs:
        coin = _coin_stat(handler)
        if coin is not None:
            stats.append(coin)

    hud_cluster.draw(handler.display, speed, limit, map_pose=map_pose,
                     reverse=reverse_of(handler),
                     automation=automation_of(handler),
                     stats=stats, speed_ring=ring, eta_text=eta_text)

    # The streak burst stays where it always was (top-centre banner slot);
    # only the persistent counter moved into the panel.
    if "streak_indicator" in ovs:
        from common.events.base import STREAK_BURST_DURATION_S
        elapsed = handler.sim_time_s - handler.streak_burst_started_at
        if 0 <= elapsed < STREAK_BURST_DURATION_S:
            streak_indicator.draw_burst(
                handler.display, handler.streak_tracker.streak_count,
                handler.sim_time_s, handler.streak_burst_started_at,
                STREAK_BURST_DURATION_S)
