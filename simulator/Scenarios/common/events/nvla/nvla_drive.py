"""
nvla_drive.py — NVLA event handlers.

nvla_manual_drive  (nvla_01):
    Manual free-roam drive. Timer starts on first movement.
    Weather stays at weather_start until weather_transition_s seconds remain,
    then lerps smoothly (smoothstep) weather_start -> weather_end across
    that final window.

    In the final park_cue_s seconds, a green parking arrow appears
    park_ahead_m metres ahead of the ego vehicle (snapped once and frozen).
    Driver is prompted: "Please park at the green spot".

    Once the timer expires, the event switches from moving-time accumulation
    to a parking/HMI handoff flow:
      - driver parks in the marked spot,
      - self-report is activated via ParkingFlow/_default_event_would_end(),
      - pygame shows "The scenario is complete, please wait for researchers",
      - event advances when self-report is submitted, or operator presses K.

    Arrow is cleared once the vehicle is parked (_show_arrow = False).
    _parking_pose itself is preserved throughout STATE_PARKED_WAITING so
    _distance_to_parking() stays valid and ParkingFlow can reach 'stopped'.
    F key:   toggle HUD visibility (hides ONLY the white top-left info
             text; banner messages and the minimap always stay visible).
    F11 key: toggle pygame fullscreen.
    H key:   cycle headlights OFF -> LOW BEAM -> HIGH BEAM -> OFF.
    K key:   manual override to start nvla_02, only after vehicle is parked.
    TAB key: DEBUG fallback — instantly toggle manual <-> TM autopilot in any
             state (suspends keyboard control, parked brake hold, and the
             ParkingFlow completion check while TM drives; ghost steering
             engages via control_source="autopilot"). Handled globally by
             run_segment.py's operator override seam (toggle_autopilot_suspend).

nvla_autopilot_drive (nvla_02):
    Traffic Manager autopilot.
    Weather locked to weather_preset. Headlights OFF by default.
    TM: -20% speed diff, auto lane-change enabled.
    F key:   toggle HUD visibility (minimap always stays visible).
    F11 key: toggle pygame fullscreen.
    H key:   cycle headlights OFF -> LOW BEAM -> HIGH BEAM -> OFF.
    TAB key: DEBUG fallback — instantly toggle TM autopilot <-> manual
             (keyboard + wheel driving) in DRIVING/PARK_CUE; ignored while
             the vehicle is frozen in PARKED_WAITING (use K there). The
             PARK_CUE freeze check is suspended while debug TM is on.
             Handled globally by run_segment.py's operator override seam
             (toggle_autopilot_suspend).

    When the timer expires the autopilot is disabled, the vehicle is
    instantly frozen via enable_constant_velocity(0,0,0), and the HMI
    self-report is activated immediately (POST /api/activate_self_report).
    The pygame banner reads "The scenario is complete, please wait for researchers".
    The event advances automatically once the participant submits the
    self-report (polled via GET /api/check_self_report_submitted once/s).
    The operator may also press K to override and advance immediately.
    Vehicle stays frozen until K or auto-advance; disable_constant_velocity()
    is called before advancing and again in teardown().

Headlight modes:
    0 = OFF
    1 = LOW BEAM  (LowBeam | Position)
    2 = HIGH BEAM (HighBeam | Position | Fog)

Available weather preset names (use in YAML):
    ClearNoon, ClearNoonWetGround, ClearSunset,
    CloudyNoon, CloudyNoonWetGround, CloudySunset,
    WetNoon, WetNoonWetGround, WetSunset,
    MidRainSunset, MidRainyNoon, MidRainyNoonWetGround, MidRainySunset,
    HardRainNoon, HardRainNoonWetGround, HardRainSunset,
    SoftRainNoon, SoftRainNoonWetGround, SoftRainSunset,
    ClearNight, CloudyNight, WetNight,
    HardRainNight, SoftRainNight

YAML knobs (nvla_01.yaml):
    duration_s            — total moving time (default 900 = 15 min)
    weather_start         — starting preset name (default ClearNoon)
    weather_end           — ending preset name   (default HardRainSunset)
    weather_transition_s  — seconds before end when lerp begins (default 120)
    park_cue_s            — seconds before end when parking cue appears (default 5)
    park_ahead_m          — metres ahead of ego to place parking cue (default 2)
    standstill_radius_m   — parking-zone radius for ParkingFlow (default 4)

YAML knobs (nvla_02.yaml):
    duration_s            — autopilot run time (default 900 = 15 min)
    tm_speed_pct_diff     — TM speed offset % (default -20)
    tm_auto_lane_change   — bool (default true)
    weather_preset        — named preset to lock (default HardRainSunset)
"""

import math
import time
import carla
import pygame

from common import audio
from common import ego as ego_mod
from common import camera as camera_mod
from common import parking_nav
from common.intro_sequence import IntroSequence
from common.telemetry import TelemetryLogger
from common.overlays import text_banner, parking_arrow, minimap
from common.overlays import hud_cluster
from .. import hud_panel

from ..base import (
    EventHandler, ParkingFlow,
    _default_event_would_end, check_self_report_submitted,
    register,
)

_COUNTDOWN_FONT_CACHE = {}


# CARLA vehicles sit with their origin ~0.5 m above the road surface.
# parking_arrow.py adds ARROW_FLOAT_HEIGHT_M (3.5 m) on top of the z
# stored in the parking dict, so we must store road-surface z, not
# the vehicle chassis z that self.loc.z reports.
_CHASSIS_HEIGHT_M = 0.5

# How often nvla_02 re-derives its ETA from the cosmetic route. The
# underlying nearest-point search is a full O(N) scan of the route polyline
# (~5000 points at 25 km), and the displayed value is whole minutes, so
# there is nothing to gain from running it per frame.
ETA_UPDATE_PERIOD_S = 0.5

# The speed governor (GOVERNOR_TAPER_KMH + _govern_speed, incl. the full
# taper-band sweep rationale) moved VERBATIM to common/speed_governor.py
# (2026-08-17) so NVHA can reuse it without a cross-quadrant import.
# Re-exported here because handlers in this module and
# Test/nav_line_and_governor_test.py import both names from this path.
from common.speed_governor import (  # noqa: F401
    GOVERNOR_TAPER_KMH, _govern_speed)


def _outward_bias(event_yaml, tag):
    """The route-selection bias, straight from the event YAML.

    Defaults to 0.0 — OPT-IN is load-bearing here. BaselineManualDriveHandler
    subclasses NvlaManualDriveHandler, and BaselineAutopilot/L2 subclass
    NvlaAutopilotDriveHandler, so anything enabled unconditionally would
    reshape the familiarization drive too.
    """
    b = float(event_yaml.get("nav_outward_bias", 0.0))
    if b > 0.0:
        print(f"[runner] {tag}: outward-progress bias {b:.2f}")
    return b


def _road_point_ahead(world, loc, yaw_deg, ahead_m):
    """(x, y, road_z) a point ahead_m in FRONT of the ego, ON the road.

    Follows the ego's driving lane forward through the waypoint graph
    (waypoint.next) so the point tracks the road through curves — a plain
    straight-line yaw projection lands the parking arrow off-road when the
    cue fires mid-turn. At junction branches the candidate best aligned
    with the vehicle heading is chosen; if the ego is driving against the
    lane's recorded direction, previous() is used so "ahead" stays ahead
    of the CAR, not of the lane. The returned z is the waypoint's
    road-surface z (what parking_arrow.py expects), so no chassis-height
    correction is needed. Falls back to the old straight-ahead projection
    (with the chassis-height z correction) if the map query fails.
    """
    yaw_rad = math.radians(yaw_deg)
    fwd_x, fwd_y = math.cos(yaw_rad), math.sin(yaw_rad)
    try:
        wp = world.get_map().get_waypoint(
            loc, project_to_road=True, lane_type=carla.LaneType.Driving)
        if wp is not None:
            lane_fwd = wp.transform.get_forward_vector()
            along = lane_fwd.x * fwd_x + lane_fwd.y * fwd_y
            step = max(float(ahead_m), 0.5)
            candidates = wp.previous(step) if along < 0.0 else wp.next(step)
            best, best_dot = None, -2.0
            for cand in candidates or []:
                cl = cand.transform.location
                dx, dy = cl.x - loc.x, cl.y - loc.y
                nrm = math.hypot(dx, dy)
                if nrm < 1e-3:
                    continue
                d = (dx * fwd_x + dy * fwd_y) / nrm
                if d > best_dot:
                    best, best_dot = cl, d
            if best is not None:
                return best.x, best.y, best.z
    except Exception as e:
        print(f"[runner] parking-arrow road snap failed ({e}); "
              f"falling back to straight-ahead projection")
    return (loc.x + ahead_m * fwd_x,
            loc.y + ahead_m * fwd_y,
            loc.z - _CHASSIS_HEIGHT_M)


# ── Weather presets ────────────────────────────────────────────────────────────────────────────
# All named presets from CARLA 0.9.15 carla.WeatherParameters.*
# Fields mirror carla.WeatherParameters attribute names exactly.
# Any preset name can be used as weather_start / weather_end (nvla_01.yaml)
# or weather_preset (nvla_02.yaml).

WEATHER_PRESETS = {
    # ── Day / clear ────────────────────────────────────────────────────────────────────
    "ClearNoon": dict(
        cloudiness=0.0,
        precipitation=0.0,
        precipitation_deposits=0.0,
        wind_intensity=0.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=75.0,
        fog_density=0.0,
        fog_distance=0.0,
        wetness=0.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "ClearNoonWetGround": dict(
        cloudiness=0.0,
        precipitation=0.0,
        precipitation_deposits=50.0,
        wind_intensity=0.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=75.0,
        fog_density=0.0,
        fog_distance=0.0,
        wetness=50.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "ClearSunset": dict(
        cloudiness=0.0,
        precipitation=0.0,
        precipitation_deposits=0.0,
        wind_intensity=0.0,
        sun_azimuth_angle=180.0,
        sun_altitude_angle=15.0,
        fog_density=0.0,
        fog_distance=0.0,
        wetness=0.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    # ── Day / cloudy ───────────────────────────────────────────────────────────────────
    "CloudyNoon": dict(
        cloudiness=35.0,
        precipitation=0.0,
        precipitation_deposits=0.0,
        wind_intensity=35.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=75.0,
        fog_density=2.0,
        fog_distance=0.0,
        wetness=0.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "CloudyNoonWetGround": dict(
        cloudiness=80.0,
        precipitation=0.0,
        precipitation_deposits=50.0,
        wind_intensity=35.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=75.0,
        fog_density=2.0,
        fog_distance=0.0,
        wetness=50.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "CloudySunset": dict(
        cloudiness=80.0,
        precipitation=0.0,
        precipitation_deposits=0.0,
        wind_intensity=35.0,
        sun_azimuth_angle=180.0,
        sun_altitude_angle=15.0,
        fog_density=2.0,
        fog_distance=0.0,
        wetness=0.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    # ── Day / wet (light rain) ───────────────────────────────────────────────────────────────
    "WetNoon": dict(
        cloudiness=20.0,
        precipitation=0.0,
        precipitation_deposits=60.0,
        wind_intensity=5.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=75.0,
        fog_density=3.0,
        fog_distance=0.0,
        wetness=60.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "WetNoonWetGround": dict(
        cloudiness=20.0,
        precipitation=0.0,
        precipitation_deposits=80.0,
        wind_intensity=5.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=75.0,
        fog_density=3.0,
        fog_distance=0.0,
        wetness=80.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "WetSunset": dict(
        cloudiness=20.0,
        precipitation=0.0,
        precipitation_deposits=60.0,
        wind_intensity=5.0,
        sun_azimuth_angle=180.0,
        sun_altitude_angle=15.0,
        fog_density=3.0,
        fog_distance=0.0,
        wetness=60.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    # ── Day / mid rain ──────────────────────────────────────────────────────────────────────
    "MidRainSunset": dict(
        cloudiness=80.0,
        precipitation=60.0,
        precipitation_deposits=60.0,
        wind_intensity=60.0,
        sun_azimuth_angle=180.0,
        sun_altitude_angle=15.0,
        fog_density=3.0,
        fog_distance=0.0,
        wetness=60.0,
        fog_falloff=0.0,
        scattering_intensity=1.0,
        mie_scattering_scale=0.03,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "MidRainyNoon": dict(
        cloudiness=80.0,
        precipitation=60.0,
        precipitation_deposits=60.0,
        wind_intensity=60.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=75.0,
        fog_density=3.0,
        fog_distance=0.0,
        wetness=60.0,
        fog_falloff=0.0,
        scattering_intensity=1.0,
        mie_scattering_scale=0.03,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "MidRainyNoonWetGround": dict(
        cloudiness=80.0,
        precipitation=60.0,
        precipitation_deposits=80.0,
        wind_intensity=60.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=75.0,
        fog_density=3.0,
        fog_distance=0.0,
        wetness=80.0,
        fog_falloff=0.0,
        scattering_intensity=1.0,
        mie_scattering_scale=0.03,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "MidRainySunset": dict(
        cloudiness=80.0,
        precipitation=60.0,
        precipitation_deposits=60.0,
        wind_intensity=60.0,
        sun_azimuth_angle=180.0,
        sun_altitude_angle=15.0,
        fog_density=3.0,
        fog_distance=0.0,
        wetness=60.0,
        fog_falloff=0.0,
        scattering_intensity=1.0,
        mie_scattering_scale=0.03,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    # ── Day / hard rain ────────────────────────────────────────────────────────────────────
    # cloudiness capped at 85 (not 100) to prevent the UE4 sky dome going
    # fully black during lerp transitions. fog_density capped at 3.5 for the
    # same reason. Visually identical to the stock preset at a snapshot but
    # safe to lerp into gradually.
    "HardRainNoon": dict(
        cloudiness=35.0,
        precipitation=100.0,
        precipitation_deposits=100.0,
        wind_intensity=90.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=75.0,
        fog_density=7.5,
        fog_distance=0.0,
        wetness=100.0,
        fog_falloff=1.0,
        scattering_intensity=1.0,
        mie_scattering_scale=0.03,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "HardRainNoonWetGround": dict(
        cloudiness=85.0,
        precipitation=100.0,
        precipitation_deposits=100.0,
        wind_intensity=90.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=75.0,
        fog_density=3.5,
        fog_distance=0.0,
        wetness=100.0,
        fog_falloff=1.0,
        scattering_intensity=1.0,
        mie_scattering_scale=0.03,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "HardRainSunset": dict(
        cloudiness=100.0,
        precipitation=100.0,
        precipitation_deposits=100.0,
        wind_intensity=90.0,
        sun_azimuth_angle=180.0,
        sun_altitude_angle=5.0,
        fog_density=7.0,
        fog_distance=0.0,
        wetness=100.0,
        fog_falloff=1.0,
        scattering_intensity=1.0,
        mie_scattering_scale=0.03,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    # ── Day / soft rain ────────────────────────────────────────────────────────────────────
    "SoftRainNoon": dict(
        cloudiness=20.0,
        precipitation=30.0,
        precipitation_deposits=50.0,
        wind_intensity=30.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=75.0,
        fog_density=3.0,
        fog_distance=0.0,
        wetness=50.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "SoftRainNoonWetGround": dict(
        cloudiness=20.0,
        precipitation=30.0,
        precipitation_deposits=70.0,
        wind_intensity=30.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=75.0,
        fog_density=3.0,
        fog_distance=0.0,
        wetness=70.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "SoftRainSunset": dict(
        cloudiness=20.0,
        precipitation=30.0,
        precipitation_deposits=50.0,
        wind_intensity=30.0,
        sun_azimuth_angle=180.0,
        sun_altitude_angle=15.0,
        fog_density=3.0,
        fog_distance=0.0,
        wetness=50.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    # ── Night ────────────────────────────────────────────────────────────────────────────
    "ClearNight": dict(
        cloudiness=0.0,
        precipitation=0.0,
        precipitation_deposits=0.0,
        wind_intensity=0.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=-90.0,
        fog_density=0.0,
        fog_distance=0.0,
        wetness=0.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "CloudyNight": dict(
        cloudiness=80.0,
        precipitation=0.0,
        precipitation_deposits=0.0,
        wind_intensity=35.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=-90.0,
        fog_density=2.0,
        fog_distance=0.0,
        wetness=0.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "WetNight": dict(
        cloudiness=20.0,
        precipitation=0.0,
        precipitation_deposits=60.0,
        wind_intensity=5.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=-90.0,
        fog_density=3.0,
        fog_distance=0.0,
        wetness=60.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "HardRainNight": dict(
        cloudiness=100.0,
        precipitation=100.0,
        precipitation_deposits=100.0,
        wind_intensity=90.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=-90.0,
        fog_density=7.0,
        fog_distance=0.0,
        wetness=100.0,
        fog_falloff=1.0,
        scattering_intensity=1.0,
        mie_scattering_scale=0.03,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    "SoftRainNight": dict(
        cloudiness=20.0,
        precipitation=30.0,
        precipitation_deposits=50.0,
        wind_intensity=30.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=-90.0,
        fog_density=3.0,
        fog_distance=0.0,
        wetness=50.0,
        fog_falloff=0.0,
        scattering_intensity=0.0,
        mie_scattering_scale=0.0,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
    # Custom (not a CARLA preset): dense fog at night, dry road. Used by the
    # three CUSTOM_* scenarios; a pedestrian 35 m ahead is still visible.
    "FoggyNight": dict(
        cloudiness=90.0,
        precipitation=0.0,
        precipitation_deposits=0.0,
        wind_intensity=10.0,
        sun_azimuth_angle=0.0,
        sun_altitude_angle=-30.0,
        fog_density=65.0,
        fog_distance=5.0,
        wetness=0.0,
        fog_falloff=0.2,
        scattering_intensity=1.0,
        mie_scattering_scale=0.03,
        rayleigh_scattering_scale=0.0331,
        dust_storm=0.0,
    ),
}


def _lerp_weather(world, preset_a, preset_b, t):
    a = WEATHER_PRESETS[preset_a]
    b = WEATHER_PRESETS[preset_b]
    wp = carla.WeatherParameters()
    for field in a:
        setattr(wp, field, a[field] + (b[field] - a[field]) * t)
    world.set_weather(wp)


def _apply_preset(world, preset_name):
    if preset_name not in WEATHER_PRESETS:
        known = ", ".join(sorted(WEATHER_PRESETS))
        raise ValueError(
            f"[runner] unknown weather preset '{preset_name}'. "
            f"Known presets: {known}"
        )
    wp = carla.WeatherParameters()
    for field, val in WEATHER_PRESETS[preset_name].items():
        setattr(wp, field, val)
    world.set_weather(wp)


# ── Shared HUD helper ──────────────────────────────────────────────────────────────────────────

def _draw_hud(display, font, lines, visible=True):
    """Render white-on-black HUD text in the top-left corner.

    Pass visible=False to skip rendering entirely (F-key toggle).
    """
    if not visible:
        return
    for i, line in enumerate(lines):
        shadow = font.render(line, True, (0,   0,   0))
        surf   = font.render(line, True, (255, 255, 255))
        display.blit(shadow, (9,  9  + i * 18))
        display.blit(surf,   (8,  8  + i * 18))


# Gap between the minimap's left edge and the current-speed dial, matching
# baseline_drive.py's SIGN_MINIMAP_GAP_PX (same top-right-corner collision).
SPEED_DIAL_MINIMAP_GAP_PX = 20


def _render_hud_panel(handler, eta_text=None):
    """Bottom HUD panel (quadrant `hud:` block): docked minimap + its ETA
    readout, limit sign (only if the event YAML sets speed_limit_kmh),
    real speed, reverse ring and the automation badge (TRUE machine-
    driving state — hud_panel.automation_of). Shared by NVLA and BASELINE."""
    hud_cluster.draw(handler.display, handler.real_speed_kmh,
                     int(handler.event_yaml.get("speed_limit_kmh", 0)),
                     map_pose=hud_panel.map_pose_of(handler),
                     reverse=hud_panel.reverse_of(handler),
                     automation=hud_panel.automation_of(handler),
                     eta_text=eta_text or None)


def _render_speed_dial(handler):
    """Live current-speed dial (black-rim odometer, PVHA's style), top-right
    — shifted left of the minimap when both occupy that corner. Participant-
    facing, so drawn unconditionally like the minimap (not gated on the F
    HUD toggle). Called from each handler's `_draw_speed_dial` method (see
    NvlaManualDriveHandler / NvlaAutopilotDriveHandler below) — overridable
    per-subclass; BaselineManualDriveHandler overrides it to a no-op since
    it draws its own dial stacked below its speed-limit sign instead."""
    if hud_cluster.ENABLED:
        # The corner minimap/ETA draws are no-ops while docked; the panel
        # carries the map, its ETA (fake in nvla_01, real in nvla_02 —
        # both must stay visible) and the dial.
        _render_hud_panel(handler, handler._hud_eta_text())
        return
    from common.overlays import speed_limit_sign
    margin_x = None
    if handler._show_minimap:
        margin_x = (minimap.MINIMAP_MARGIN_PX + minimap.MINIMAP_SIZE_PX
                    + SPEED_DIAL_MINIMAP_GAP_PX)
    speed_limit_sign.draw_current_speed_dial(
        handler.display, handler.real_speed_kmh, margin_x=margin_x,
        gap_below_sign=-speed_limit_sign.DEFAULT_DIAMETER)


# ── Headlight cycle helper ─────────────────────────────────────────────────────────────────

_HEADLIGHT_LABELS = ["OFF", "LOW BEAM", "HIGH BEAM"]


def _cycle_headlights(vehicle, current_mode):
    new_mode = (current_mode + 1) % 3
    try:
        if new_mode == 0:
            lights = carla.VehicleLightState.NONE
        elif new_mode == 1:
            lights = (
                carla.VehicleLightState.LowBeam
                | carla.VehicleLightState.Position
            )
        else:
            lights = (
                carla.VehicleLightState.HighBeam
                | carla.VehicleLightState.Position
                | carla.VehicleLightState.Fog
            )
        vehicle.set_light_state(carla.VehicleLightState(lights))
        print(f"[runner] headlights -> {_HEADLIGHT_LABELS[new_mode]}")
    except Exception as e:
        print(f"[runner] headlight cycle error: {e}")
        return current_mode
    return new_mode


# ── Debug autopilot toggle (TAB key) ───────────────────────────────────────────────────────────

def _debug_toggle_autopilot(handler, event_tag,
                            tm_speed_pct_diff=None, tm_auto_lane_change=None,
                            via="TAB pressed"):
    """Debug fallback shared by both NVLA handlers via their
    toggle_autopilot_suspend overrides — reachable from the runner's global
    TAB key (run_segment.py's event-drain interception) and the dashboard's
    operator button: instantly hand the vehicle to Traffic Manager
    autopilot, or take it back to manual, in any event/state. Tracks
    authority via handler._tm_on and keeps the ghost-drive contract
    (handler.control_source) in sync so the G29 mirrors TM steering while it
    drives. The shared control is zeroed on every switch so a stale
    throttle/brake from the previous authority isn't re-applied by the
    runner. `via` labels the trigger in the log line.
    """
    if handler._tm_on:
        try:
            handler.vehicle.set_autopilot(False)
        except Exception as e:
            print(f"[runner] {event_tag}: debug autopilot disable error: {e}")
            return
        handler._tm_on = False
        handler.control_source = "manual"
        print(f"[runner] {event_tag}: {via} — debug switch to MANUAL control")
    else:
        try:
            tm = handler.client.get_trafficmanager()
            handler.vehicle.set_autopilot(True, tm.get_port())
            if tm_speed_pct_diff is not None:
                tm.vehicle_percentage_speed_difference(handler.vehicle,
                                                       tm_speed_pct_diff)
            if tm_auto_lane_change is not None:
                tm.auto_lane_change(handler.vehicle, tm_auto_lane_change)
        except Exception as e:
            print(f"[runner] {event_tag}: debug autopilot enable error: {e}")
            return
        handler._tm_on = True
        handler.control_source = "autopilot"
        print(f"[runner] {event_tag}: {via} — debug switch to TM AUTOPILOT")
    handler.control.throttle = 0.0
    handler.control.brake = 0.0
    handler.control.steer = 0.0
    handler.control.reverse = False


# ── nvla_manual_drive ──────────────────────────────────────────────────────────────────────────

@register("nvla_manual_drive")
class NvlaManualDriveHandler(EventHandler):
    """
    NVLA phase 1: manual free-roam with weather transition, dynamic parking cue,
    and PVHA-style HMI self-report handoff.

    Key invariant: self._parking_pose is set once in _maybe_activate_parking_cue()
    and is NEVER cleared while in STATE_PARKED_WAITING.  This ensures
    _distance_to_parking() always returns a valid finite distance so
    ParkingFlow.update() can reach the 'stopped' state and poll Flask.

    Arrow visibility is controlled separately by self._show_arrow (True while
    in STATE_PARK_CUE, set to False on entering STATE_PARKED_WAITING).
    """

    STATE_DRIVING = "driving"
    STATE_PARK_CUE = "park_cue"
    STATE_PARKED_WAITING = "parked_waiting"

    # Park-cue beep, fired once on the DRIVING -> PARK_CUE transition
    # (single funnel in per_frame: covers both the timer path and the
    # operator K-force). PLACEHOLDER SOUND: prompt_chime is provisional —
    # the owner expects to swap in a dedicated neutral attention beep.
    # Distinct from the parking_success chime ParkingFlow plays later, on
    # the actual stop. BASELINE's baseline_manual_drive inherits this
    # unchanged (same beep, same latch); retune per event via the YAML's
    # on_park_cue slot, None disables.
    PARK_AUDIO_SLOT    = "on_park_cue"
    PARK_AUDIO_DEFAULT = "prompt_chime"

    def __init__(self, event_yaml, route, world, vehicle, stream,
                 display, width, height, font, control, clock,
                 telemetry_dir, font_face=None, client=None, context=None,
                 **_):
        # `context` must be NAMED and FORWARDED — it used to fall into **_
        # and be dropped, leaving self.context = None for every NVLA event.
        # Nothing depends on it today, which is exactly why the bug survived
        # unnoticed; keep the forwarding so the next thing that does read
        # quadrant-scope state is not silently inert. Same idiom as the NVHA
        # handlers (obstructed_drive.py:65,70).
        super().__init__(event_yaml, route, world, vehicle, stream,
                         display, width, height, font, control, clock,
                         telemetry_dir, font_face, client=client,
                         context=context)

        self.duration_s           = float(event_yaml.get("duration_s", 900))
        self.move_threshold_mps   = float(event_yaml.get("move_threshold_mps", 0.5))
        self.weather_start        = event_yaml.get("weather_start", "ClearNoon")
        self.weather_end          = event_yaml.get("weather_end",   "HardRainSunset")
        self.weather_transition_s = float(event_yaml.get("weather_transition_s", 120))

        self.park_cue_s           = float(event_yaml.get("park_cue_s", 5.0))
        self.park_ahead_m         = float(event_yaml.get("park_ahead_m", 2.0))
        self.standstill_radius_m  = float(event_yaml.get("standstill_radius_m", 4.0))

        self._timer_started       = False
        self._moving_time_s       = 0.0
        # The countdown keeps running (in real time) while the parking arrow
        # is shown. Kept apart from _moving_time_s, which is saved as data.
        self._park_cue_elapsed_s  = 0.0
        # Finish button: offered once the time is up and the car is not parked.
        self._finish_button_rect  = None
        self._finished_time_up    = False
        self._state               = self.STATE_DRIVING
        self._weather_cue_played  = False
        # One-shot latch for the park-cue beep (see PARK_AUDIO_SLOT above).
        self._park_cue_beeped     = False

        # _parking_pose is set once and kept alive for the full parking phase.
        # _show_arrow controls whether the AR arrow is rendered (cleared on park).
        self._parking_pose        = None
        self._show_arrow          = False
        self._parking_flow        = None
        # Way to the parking spot on the minimap, from the parking cue on.
        self._road_map            = world.get_map()
        self._road_graph          = parking_nav.RoadGraph(self._road_map)
        self._parking_nav         = None

        # Cached ego transform updated every frame. Used as the camera
        # viewpoint for AR projection; avoids touching stream internals
        # (stream.last_transform is only set by the internal camera callback
        # which never fires under the ROS bridge pipeline).
        self._cached_tf           = None

        self._headlight_mode      = 0
        self._h_key_was_down      = False
        # True at init: a K still held from advancing the previous event
        # must not register as a fresh press on frame 1 (it would force
        # the parking cue instantly). Requires release + re-press.
        self._k_key_was_down      = True

        # ── TAB key (global, run_segment.py): debug TM-autopilot fallback
        # (see _debug_toggle_autopilot / toggle_autopilot_suspend) ───────────
        self._tm_on               = False

        # F/F11 HUD + fullscreen toggle state comes from EventHandler.__init__
        # (session-scope: a hide persists across events; do NOT re-set it here).

        self.tlog = TelemetryLogger(self.event_id, telemetry_dir)

        self.sim_time_s     = 0.0
        self.loc            = None
        self.yaw_deg        = 0.0
        self.speed_mps      = 0.0
        self.real_speed_kmh = 0.0

        # Timed intro instruction sequence (YAML top-level `intro_messages:`
        # block — the §22 mechanism via the shared IntroSequence; wired the
        # same way as the NVHA direct-EventHandler subclasses). lock_driving
        # holds the car with a brake overwrite from frame 1 until the ONSET
        # of the last message. The hold cannot start the drive-duration
        # timer: that arms off the REAL vehicle speed (self.speed_mps read
        # from get_velocity each frame), and a brake-held car never crosses
        # move_threshold_mps — so the full duration_s of MOVING time is
        # preserved, and the duration-keyed weather lerp (gated on
        # _timer_started) stays dormant through the freeze. No block = no-op.
        self._intro = IntroSequence(event_yaml, self.event_id)

        self._show_minimap = bool(event_yaml.get("minimap", True))
        if self._show_minimap:
            n_seg = minimap.precompute(world)
            print(f"[runner] nvla_01: minimap precomputed: {n_seg} road segments")

        # ── Forward nav line + fake ETA (both OPT-IN, default OFF) ───────────
        # BASELINE's manual handler subclasses this one and does not override
        # _render_hud, so anything enabled unconditionally here would also
        # appear on baseline_01 — a nav line and a fake "34 min" ETA on a
        # familiarization drive. Only NVLA/events/nvla_01.yaml opts in.
        self._nav_path = bool(event_yaml.get("nav_path", False))
        self._nav_seed = int(event_yaml.get("nav_seed", 1107))
        # world.get_map() is cached ONCE — never call it per frame.
        self._carla_map = world.get_map() if self._nav_path else None

        fake = event_yaml.get("fake_eta") or {}
        self._fake_eta_start_min = int(fake.get("start_min", 0))
        self._fake_eta_s_per_min = float(fake.get("real_s_per_min", 120.0))
        self._fake_eta_t0 = None      # armed when the car first moves
        if self._fake_eta_start_min > 0:
            print(f"[runner] nvla_01: fake ETA starts at "
                  f"{self._fake_eta_start_min} min, -1 min every "
                  f"{self._fake_eta_s_per_min:.0f}s once moving")
        if self._nav_path:
            print(f"[runner] nvla_01: forward nav line ON (seed "
                  f"{self._nav_seed})")

        self._outward_bias = _outward_bias(event_yaml, "nvla_01")
        self._max_speed_kmh = float(event_yaml.get("max_speed_kmh", 0.0))
        if self._max_speed_kmh > 0.0:
            print(f"[runner] nvla_01: speed governed to "
                  f"{self._max_speed_kmh:.0f} km/h")

        _apply_preset(world, self.weather_start)
        print(f"[runner] nvla_manual_drive: weather set to {self.weather_start}")
        print(
            f"[runner] nvla_01: weather transitions from '{self.weather_start}' "
            f"-> '{self.weather_end}' in last {self.weather_transition_s:.0f}s"
        )
        print(
            f"[runner] nvla_01: park cue appears in final "
            f"{self.park_cue_s:.1f}s at {self.park_ahead_m:.1f}m ahead"
        )
        # Opt-in `headlights_on: true`: start on low beam (H still cycles).
        if event_yaml.get("headlights_on", False):
            self._headlight_mode = _cycle_headlights(self.vehicle, 0)
        print(f"[runner] nvla_01: headlights "
              f"{_HEADLIGHT_LABELS[self._headlight_mode]} — press H to cycle (OFF/LOW/HIGH)")
        print("[runner] nvla_01: press F to toggle HUD | press F11 to toggle fullscreen")
        print("[runner] nvla_01: manual override after parking — press K")
        print("[runner] nvla_01: debug fallback — press TAB to toggle manual <-> TM autopilot")

    def toggle_autopilot_suspend(self, source="operator"):
        """Operator override seam (runner TAB key / dashboard button):
        instantly toggle between manual control and a debug-engaged TM
        autopilot, in any state — the same shared _debug_toggle_autopilot
        flip nvla_02 uses, now the sole trigger (replaces the old O-key
        fallback)."""
        _debug_toggle_autopilot(self, "nvla_01",
                                via=f"autopilot toggle ({source})")

    def _time_left_s(self):
        return max(0.0, self.duration_s - self._moving_time_s
                   - self._park_cue_elapsed_s)

    def _can_finish_unparked(self):
        return (self._state == self.STATE_PARK_CUE
                and self._time_left_s() <= 0.0)

    def _finish_time_up(self, source):
        """End the drive as a valid round although the car is not parked."""
        if self._complete:
            return
        self._finished_time_up = True
        self._complete = True
        # record_scenario.py looks for this marker to save the round.
        print(f"[runner] event_finished_time_up {self.event_id} "
              f"(not parked; source={source})")

    def handle_event(self, ev):
        if (ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1
                and self._can_finish_unparked()
                and self._finish_button_rect is not None
                and self._finish_button_rect.collidepoint(ev.pos)):
            self._finish_time_up("button click")
            return
        super().handle_event(ev)

    def _draw_finish_button(self):
        self._finish_button_rect = None
        if not self._can_finish_unparked():
            return
        font = _COUNTDOWN_FONT_CACHE.get("finish")
        if font is None:
            font = pygame.font.SysFont("arial", 34, bold=True)
            _COUNTDOWN_FONT_CACHE["finish"] = font
        label = font.render("TIME'S UP - FINISH SCENARIO  [K]", True,
                            (255, 255, 255))
        rect = label.get_rect().inflate(72, 40)
        rect.center = (self.width // 2, int(self.height * 0.32))
        pygame.draw.rect(self.display, (20, 135, 70), rect, border_radius=12)
        pygame.draw.rect(self.display, (255, 255, 255), rect, 3,
                         border_radius=12)
        self.display.blit(label, label.get_rect(center=rect.center))
        self._finish_button_rect = rect

    def per_frame(self, sim_time_s, dt_s, keys, wheel_active=False):
        self._update_ego_pose(sim_time_s)

        # F/F11: shared base helper (persists the HUD choice across events).
        self._update_hud_fullscreen_toggle(keys)

        # ── H key: cycle headlights ───────────────────────────────────────────────────
        h_down = keys[pygame.K_h]
        if h_down and not self._h_key_was_down:
            self._headlight_mode = _cycle_headlights(self.vehicle, self._headlight_mode)
        self._h_key_was_down = h_down

        k_down = keys[pygame.K_k]

        if (self._state in (self.STATE_DRIVING, self.STATE_PARK_CUE)
                and not self._tm_on):
            ego_mod.apply_keyboard_control_no_send(
                self.control, keys, wheel_active=wheel_active
            )

        # Intro instruction lock (§22 pattern): arm on the first frame
        # (lock mode) and, while engaged, overwrite the shared control
        # AFTER the input merge above — throttle 0 / brake 1 / steer 0, no
        # hand_brake (the runner sends the merged control once after
        # per_frame, so the hold beats keyboard/wheel input). Unlock is
        # one-shot and just stops the overwrite; control_source stays
        # "manual" throughout (NVLA_01 is fully manual). The overwrite
        # never touches self.speed_mps, so the on-move timer below reads
        # the real (zero) speed and cannot arm during the freeze. The
        # helper prints the one-shot unlock log line here.
        self._intro.update(sim_time_s, self.control.throttle)
        if self._intro.lock_engaged(sim_time_s):
            self.control.throttle = 0.0
            self.control.brake = 1.0
            self.control.steer = 0.0

        if self.speed_mps >= self.move_threshold_mps and self._timer_started is False:
            self._timer_started = True
            print("[runner] nvla_01: timer started (vehicle moving)")
            if self._fake_eta_start_min > 0:
                self._fake_eta_t0 = sim_time_s

        # Forward nav line: keep ~PATH_AHEAD_M of road drawn ahead of the
        # car, re-picking a random branch only when the driver goes a
        # different way. Internally throttled.
        if self._nav_path and self._carla_map is not None:
            minimap.update_path(self._carla_map, self.loc, self.yaw_deg,
                                speed_mps=self.speed_mps,
                                reverse=bool(self.control.reverse),
                                seed=self._nav_seed,
                                outward_bias=self._outward_bias)

        if self._state == self.STATE_DRIVING:
            if self.speed_mps >= self.move_threshold_mps:
                self._moving_time_s += dt_s
            if self._timer_started:
                self._update_weather()
            self._maybe_activate_parking_cue()
            if k_down and not self._k_key_was_down and self._parking_pose is None:
                self._force_parking_cue()

        elif self._state == self.STATE_PARK_CUE:
            self._park_cue_elapsed_s += dt_s
            if self._timer_started:
                self._update_weather()
            self._update_parking_flow()
            self._update_parking_nav()
            if self._parking_flow and self._parking_flow.state == "stopped":
                self._enter_parked_waiting()
            elif (k_down and not self._k_key_was_down
                    and self._can_finish_unparked()):
                self._finish_time_up("K key")

        elif self._state == self.STATE_PARKED_WAITING:
            # Debug autopilot (TAB) suspends the parked hold entirely: no
            # brake hold fighting TM, and no ParkingFlow update (driving off
            # under TM must not trip the 'resumed' transition and auto-advance).
            if not self._tm_on:
                self.control.throttle = 0.0
                self.control.brake = 1.0
                self.control.steer = 0.0
                self.control.reverse = False

                # _parking_pose is preserved here (never None) so dist stays finite
                # and ParkingFlow can reach 'stopped' and poll the Flask endpoint.
                if self._parking_flow is not None:
                    dist = self._distance_to_parking()
                    if self._parking_flow.update(dist, self.speed_mps):
                        self._complete = True

            if k_down and not self._k_key_was_down:
                print("[runner] nvla_01: K pressed — manual advance to autopilot")
                self._complete = True

        self._k_key_was_down = k_down

        # Park-cue beep: latch on the frame the state first reads PARK_CUE,
        # whichever path put it there (timer or operator K). A missing
        # sound degrades to one warning + silence (audio contract).
        if self._state == self.STATE_PARK_CUE and not self._park_cue_beeped:
            self._park_cue_beeped = True
            audio.play_slot(self.event_yaml, self.PARK_AUDIO_SLOT,
                            default=self.PARK_AUDIO_DEFAULT)

        # LAST control write of the frame — after the keyboard merge above and
        # after the runner's wheel merge, and before the runner sends it.
        _govern_speed(self.control, self.real_speed_kmh, self._max_speed_kmh)

        self._render_camera_frame()
        self._render_hud()
        self._log_telemetry()

    def _update_ego_pose(self, sim_time_s):
        tf = self.vehicle.get_transform()
        self._cached_tf = tf
        self.loc = tf.location
        self.yaw_deg = tf.rotation.yaw
        vel = self.vehicle.get_velocity()
        self.speed_mps = math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
        self.real_speed_kmh = 3.6 * self.speed_mps
        self.sim_time_s = sim_time_s

    def _update_weather(self):
        if self.weather_start == self.weather_end:
            return   # constant weather: no transition, cue or rain sound
        time_left = self.duration_s - self._moving_time_s
        if time_left >= self.weather_transition_s:
            return
        if not self._weather_cue_played:
            self._weather_cue_played = True
            from common import audio
            audio.play_slot(self.event_yaml, "on_weather_change",
                            default="weather_worsen")
            # The lerp toward weather_end has begun — bring the rain bed in
            # under it (crossfades from the event's starting ambience).
            audio.ambience("ambience_rain_light")
        raw = 1.0 - (time_left / self.weather_transition_s)
        raw = max(0.0, min(1.0, raw))
        t = raw * raw * (3.0 - 2.0 * raw)
        _lerp_weather(self.world, self.weather_start, self.weather_end, t)

    def _maybe_activate_parking_cue(self):
        if not self._timer_started:
            return
        time_left = self.duration_s - self._moving_time_s
        if time_left > self.park_cue_s:
            return

        # Road-snapped point ahead (follows the lane through curves); the
        # returned z is road-surface z, which is what parking_arrow.py needs.
        px, py, road_z = _road_point_ahead(
            self.world, self.loc, self.yaw_deg, self.park_ahead_m)
        self._parking_pose = {
            "x": px,
            "y": py,
            "z": road_z,
            "radius": self.standstill_radius_m,
        }
        self._show_arrow = True
        self._parking_flow = ParkingFlow(
            parking=self._parking_pose,
            end_trigger={"type": "parking_zone"},
            event_id=self.event_id,
        )
        self._state = self.STATE_PARK_CUE
        print(
            f"[runner] nvla_01: parking cue activated at "
            f"({self._parking_pose['x']:.2f}, {self._parking_pose['y']:.2f}, "
            f"road_z={road_z:.2f})"
        )

    def _force_parking_cue(self):
        """K-key override: activate parking cue immediately."""
        px, py, road_z = _road_point_ahead(
            self.world, self.loc, self.yaw_deg, self.park_ahead_m)
        self._parking_pose = {
            "x": px,
            "y": py,
            "z": road_z,
            "radius": self.standstill_radius_m,
        }
        self._show_arrow = True
        self._parking_flow = ParkingFlow(
            parking=self._parking_pose,
            end_trigger={"type": "parking_zone"},
            event_id=self.event_id,
        )
        self._state = self.STATE_PARK_CUE
        print(
            f"[runner] nvla_01: K pressed — parking cue forced at "
            f"({self._parking_pose['x']:.2f}, {self._parking_pose['y']:.2f})"
        )

    def _distance_to_parking(self):
        if self._parking_pose is None or self.loc is None:
            return float("inf")
        dx = self.loc.x - self._parking_pose["x"]
        dy = self.loc.y - self._parking_pose["y"]
        dz = self.loc.z - self._parking_pose["z"]
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    def _update_parking_flow(self):
        if self._parking_flow is None:
            return
        dist = self._distance_to_parking()
        self._parking_flow.update(dist, self.speed_mps)

    def _parking_avoid_xy(self):
        """Positions of roadblocks the way to the spot must go around."""
        return []

    def _update_parking_nav(self):
        if self._parking_pose is None:
            return
        if self._parking_nav is None:
            pose = dict(self._parking_pose)
            if "yaw" not in pose:
                wp = self._road_map.get_waypoint(
                    carla.Location(pose["x"], pose["y"], pose["z"]))
                pose["yaw"] = wp.transform.rotation.yaw
            self._parking_nav = parking_nav.ParkingNav(self._road_graph, pose)
        self._parking_nav.update(self.loc.x, self.loc.y, self.yaw_deg,
                                 self._parking_avoid_xy())

    def _parking_banner_text(self):
        text = "Please park at the green spot"
        dist = self._parking_nav.distance_m if self._parking_nav else None
        if dist is None or dist <= parking_nav.NEAR_SPOT_M:
            return text
        return f"{text}\nFollow the blue line on the map: {round(dist, -1):.0f} m"

    def _enter_parked_waiting(self):
        if self._state == self.STATE_PARKED_WAITING:
            return
        self._state = self.STATE_PARKED_WAITING
        # Hide the AR arrow but keep _parking_pose alive so _distance_to_parking()
        # continues to return a valid finite value.  ParkingFlow needs a finite
        # distance to stay in / re-enter the 'stopped' state and poll Flask.
        self._show_arrow = False
        if self._parking_nav is not None:
            self._parking_nav.close()
        self.control.throttle = 0.0
        self.control.brake = 1.0
        self.control.steer = 0.0
        self.control.reverse = False
        print("[runner] nvla_01: vehicle parked; awaiting HMI self-report or K override")

    def _render_camera_frame(self):
        if self.stream.surface is not None:
            self.display.blit(self.stream.surface, (0, 0))
        else:
            self.display.fill((10, 10, 20))

        # Arrow rendered only while _show_arrow is True (STATE_PARK_CUE phase).
        if self._show_arrow and self._parking_pose is not None:
            if self._cached_tf is None:
                return
            class _TfProxy:
                def __init__(self, tf):
                    self.last_transform = tf
            parking_arrow.draw(
                self.display,
                _TfProxy(self._cached_tf),
                self._parking_pose,
                self.width,
                self.height,
                camera_mod.ACTIVE_FOV,
            )

    def _render_hud(self):
        time_left = self._time_left_s()
        mins = int(time_left) // 60
        secs = int(time_left) % 60

        hud = [
            f"event: {self.event_id}",
            f"speed: {self.real_speed_kmh:5.1f} km/h   "
            f"pos: ({self.loc.x:6.1f}, {self.loc.y:6.1f})",
            f"[H] headlights: {_HEADLIGHT_LABELS[self._headlight_mode]}",
            "WASD/wheel drive | R reverse | [K] park | [TAB] autopilot | [F] HUD | [F11] fullscreen",
        ]

        if self._tm_on:
            hud.append("DEBUG: TM AUTOPILOT ACTIVE — press TAB to return to manual")
        if not self._timer_started:
            hud.append("Drive to start timer...")

        _draw_hud(self.display, self.font, hud, visible=self._hud_visible)

        # Banner messages are participant-facing and deliberately NOT gated
        # on the F HUD toggle (2026-08-11, owner request — F hides ONLY the
        # white top-left info text, in every quadrant).
        if self._state == self.STATE_PARK_CUE:
            text_banner.draw(self.display, self._parking_banner_text())
        elif self._state == self.STATE_PARKED_WAITING:
            text_banner.draw(self.display, "The scenario is complete, please wait for researchers")

        # Intro instruction banner (centre, y=0.18): participant-facing, so
        # shown regardless of the operator's F HUD toggle. Drawn BEFORE the
        # minimap so the top-right map (message 4 points at it) always
        # renders on top and is never covered by the banner box. No-op once
        # the sequence has finished / when no intro_messages block is set.
        self._intro.draw(self.display, self.sim_time_s)

        # Minimap is deliberately NOT gated on _hud_visible — F hides ONLY
        # the white HUD text; the map (and banners) stay up.
        if self._show_minimap:
            minimap.draw(self.display, self.loc.x, self.loc.y,
                         self.yaw_deg, self.width, self.height)
            eta = self._fake_eta_text()
            if eta:
                minimap.draw_eta(self.display, eta, self.width, self.height)

        self._draw_speed_dial()

        countdown_text = f"TIME REMAINING  {mins:02d}:{secs:02d}"
        countdown_font = _COUNTDOWN_FONT_CACHE.get(32)
        if countdown_font is None:
            countdown_font = pygame.font.SysFont("monospace", 32, bold=True)
            _COUNTDOWN_FONT_CACHE[32] = countdown_font

        countdown_surf = countdown_font.render(countdown_text, True, (70, 220, 255))
        countdown_shadow = countdown_font.render(countdown_text, True, (0, 0, 0))
        pad_x, pad_y = 16, 10
        panel_w = countdown_surf.get_width() + pad_x * 2
        panel_h = countdown_surf.get_height() + pad_y * 2
        panel_x = max(8, (self.width - panel_w) // 2)
        panel_y = 14

        panel = pygame.Surface((panel_w, panel_h), pygame.SRCALPHA)
        panel.fill((5, 18, 28, 210))
        pygame.draw.rect(panel, (70, 220, 255, 230), panel.get_rect(), 2,
                         border_radius=8)
        panel.blit(countdown_shadow, (pad_x + 2, pad_y + 2))
        panel.blit(countdown_surf, (pad_x, pad_y))
        self.display.blit(panel, (panel_x, panel_y))
        self._draw_finish_button()

    def _draw_speed_dial(self):
        _render_speed_dial(self)

    def _hud_eta_text(self):
        return self._fake_eta_text() if self._show_minimap else ""

    def _fake_eta_text(self):
        """The deliberately-slow ETA: starts at `start_min` and drops one
        minute per `real_s_per_min` seconds, so it decays at roughly half
        real time and the drive visibly overruns its own estimate.

        Shown from frame one at the full start value; the DECAY is what
        arms on first movement (_fake_eta_t0), so the countdown doesn't
        burn through the pre-drive intro freeze. Floored at 1 min. Empty
        string when not configured — which is how BASELINE, whose YAML has
        no fake_eta block, shows nothing at all.
        """
        if self._fake_eta_start_min <= 0:
            return ""
        if self._fake_eta_t0 is None:
            return f"ETA: {self._fake_eta_start_min} min"
        elapsed = max(0.0, self.sim_time_s - self._fake_eta_t0)
        lost = int(elapsed // self._fake_eta_s_per_min)
        return f"ETA: {max(1, self._fake_eta_start_min - lost)} min"

    def _log_telemetry(self):
        self.tlog.log_frame(
            sim_time_s=self.sim_time_s,
            real_speed_kmh=self.real_speed_kmh,
            displayed_speed_kmh="",
            band="", streak_count=0, coin_count=0,
            ego_x=self.loc.x, ego_y=self.loc.y, ego_z=self.loc.z,
            ego_yaw=self.yaw_deg,
            throttle=self.control.throttle,
            brake=self.control.brake,
            steer=self.control.steer,
            event_id=self.event_id,
            lap_number=0,
        )

    def teardown(self):
        # Safety: never leak a debug-enabled TM autopilot into the next event.
        if self._tm_on:
            try:
                self.vehicle.set_autopilot(False)
                print("[runner] nvla_01: debug TM autopilot disabled at teardown")
            except Exception as e:
                print(f"  (debug autopilot disable error: {e})")
        # Release the parked brake hold from the shared control (§17.4
        # convention): nvla_02 never writes the control while TM drives, so a
        # leaked brake=1.0 would be re-applied by the runner and fight TM.
        self.control.throttle = 0.0
        self.control.brake = 0.0
        self.control.steer = 0.0
        self.control.reverse = False
        # The nav line lives in minimap's MODULE-level state, so it would
        # otherwise ghost into the next event — including BASELINE's later
        # events, which never touch the minimap's route/path state at all.
        # clear_path() also resets the branch-chooser counters, so read them
        # first. `no_exit` > 0 means the walker had to enter an avoid region
        # because every road ahead led in — worth knowing, and invisible
        # before 2026-08-04.
        if self._nav_path:
            print(f"[runner] nvla_01: nav walker {minimap.path_stats()}")
        minimap.clear_path()
        if self._parking_nav is not None:
            self._parking_nav.close()
        try:
            self.tlog.close()
        except Exception as e:
            print(f"  (telemetry close error: {e})")
        print(
            f"[runner] nvla_01 teardown: moving_time={self._moving_time_s:.1f}s "
            f"state={self._state} "
            f"headlights_final={_HEADLIGHT_LABELS[self._headlight_mode]}"
        )
        return {
            "moving_time_s": self._moving_time_s,
            "final_state": self._state,
            "finished_time_up_unparked": self._finished_time_up,
            "headlight_mode_at_end": self._headlight_mode,
            "headlight_label_at_end": _HEADLIGHT_LABELS[self._headlight_mode],
        }


# ── nvla_autopilot_drive ─────────────────────────────────────────────────────────────────────────

@register("nvla_autopilot_drive")
class NvlaAutopilotDriveHandler(EventHandler):
    """
    NVLA phase 2: Traffic Manager autopilot with parking-cue end flow
    (mirrors nvla_01).

    States:
        STATE_DRIVING        — TM autopilot running, timer counting down.
        STATE_PARK_CUE       — green arrow visible; the TM keeps driving
                               (slowed) to the arrow and disengages on
                               arrival at standstill_radius_m (K: operator
                               override — park on the spot).
        STATE_PARKED_WAITING — vehicle frozen, arrow hidden, self-report active.
                               check_self_report_submitted() polled once/sec.
                               K key: operator override.
    """

    STATE_DRIVING        = "driving"
    STATE_PARK_CUE       = "park_cue"
    STATE_PARKED_WAITING = "parked_waiting"

    # Overridable mood/engagement knobs. Subclasses (e.g. the BASELINE
    # quadrant's baseline_autopilot_drive) set the audio/banner attrs to None
    # to disable the cue, or ENGAGE_ON_INIT to False to delay TM engagement.
    ENGAGE_ON_INIT       = True
    ENGAGE_AUDIO_SLOT    = "on_takeover"
    ENGAGE_AUDIO_DEFAULT = "takeover_engage"
    PARK_BANNER_TEXT     = "Autopilot is failing, parking at the green zone"
    PARK_AUDIO_SLOT      = "on_autopilot_fail"
    PARK_AUDIO_DEFAULT   = "takeover_fail"
    # Arrival chime at the parking spot: the autopilot events park via the
    # freeze path in _enter_parked_waiting, NOT ParkingFlow, so base.py's
    # parking_success never fires for them — without this the freeze + HMI
    # self-report activation moment is silent. Default = the SAME
    # parking_success chime ParkingFlow plays for nvla_01, so arrival
    # sounds identical across events (PLACEHOLDER — owner to confirm).
    # Retune per event via the YAML's on_parking_stop slot, None disables.
    # BASELINE's autopilot/L2 handlers inherit this unchanged.
    PARKED_AUDIO_SLOT    = "on_parking_stop"
    PARKED_AUDIO_DEFAULT = "parking_success"
    # False (NVLA since 2026-08-11, and BASELINE): the TM keeps driving --
    # slowed to PARK_APPROACH_SPEED_PCT_DIFF -- and disengages on ARRIVAL at
    # the arrow. True: legacy cut-out-and-coast (autopilot cuts out the
    # moment the cue fires; owner retired it for nvla_02 — the sudden dead
    # pedal read as a bug, not a parking manoeuvre).
    DISENGAGE_ON_PARK_CUE        = False
    PARK_APPROACH_SPEED_PCT_DIFF = 70.0   # 70% below limit ~= walking-pace crawl

    def __init__(self, event_yaml, route, world, vehicle, stream,
                 display, width, height, font, control, clock,
                 telemetry_dir, font_face=None, client=None, context=None,
                 **_):
        # `context` must be NAMED and FORWARDED — it used to fall into **_
        # and be dropped, leaving self.context = None for every NVLA event.
        # Nothing depends on it today, which is exactly why the bug survived
        # unnoticed; keep the forwarding so the next thing that does read
        # quadrant-scope state is not silently inert. Same idiom as the NVHA
        # handlers (obstructed_drive.py:65,70).
        super().__init__(event_yaml, route, world, vehicle, stream,
                         display, width, height, font, control, clock,
                         telemetry_dir, font_face, client=client,
                         context=context)

        self.duration_s          = float(event_yaml.get("duration_s", 900))
        self.tm_speed_pct_diff   = float(event_yaml.get("tm_speed_pct_diff", -20))
        self.tm_auto_lane_change = bool(event_yaml.get("tm_auto_lane_change", True))
        self.weather_preset      = event_yaml.get("weather_preset", "HardRainSunset")

        self._elapsed_s          = 0.0
        self._state              = self.STATE_DRIVING
        self._headlight_mode     = 0
        self._h_key_was_down     = False
        # True at init: a K still held from advancing the previous event
        # must not force the parking cue on frame 1 (skips the whole
        # autopilot phase). Requires release + re-press.
        self._k_key_was_down     = True
        self._velocity_frozen    = False
        self._last_poll_time     = 0.0   # throttle check_self_report_submitted
        # Whether the self-report activation POST has actually succeeded —
        # _enter_parked_waiting only fires it once; without this flag a
        # single dropped request left the participant frozen with no
        # self-report ever shown (see base.py's ParkingFlow for the same fix).
        self._self_report_activated = False

        # ── Parking cue (same end-flow as nvla_01) ────────────────────────────
        self._park_cue_s          = float(event_yaml.get("park_cue_s", 5.0))
        self._park_ahead_m        = float(event_yaml.get("park_ahead_m", 35))
        self._standstill_radius_m = float(event_yaml.get("standstill_radius_m", 15))
        self._parking_pose        = None
        self._show_arrow          = False
        self._parking_flow        = None
        self._cached_tf           = None

        # F/F11 HUD + fullscreen toggle state comes from EventHandler.__init__
        # (session-scope: a hide persists across events; do NOT re-set it here).

        self._show_minimap = bool(event_yaml.get("minimap", True))
        if self._show_minimap and not minimap.is_precomputed():
            n_seg = minimap.precompute(world)
            print(f"[runner] nvla_02: minimap precomputed: {n_seg} road segments")

        # ── Forward nav line (OPT-IN, default OFF) ──────────────────────────
        # Same opt-in discipline as nvla_01: BASELINE's autopilot/L2 handlers
        # subclass this class, so anything enabled here by default would show
        # up on baseline_02/03 too.
        self._nav_path = bool(event_yaml.get("nav_path", False))
        self._nav_seed = int(event_yaml.get("nav_seed", 1107))
        self._carla_map = world.get_map()   # cached ONCE, never per frame
        self._route_total_m = 0.0
        self._outward_bias = _outward_bias(event_yaml, "nvla_02")
        # Applies to the TAB-debug manual mode only — under TM autopilot the
        # runner never sends this control (the authority contract), so the
        # TM's own tm_speed_pct_diff governs the automated drive.
        self._max_speed_kmh = float(event_yaml.get("max_speed_kmh", 0.0))
        if self._max_speed_kmh > 0.0:
            print(f"[runner] nvla_02: manual-mode speed governed to "
                  f"{self._max_speed_kmh:.0f} km/h")

        _apply_preset(world, self.weather_preset)
        print(f"[runner] nvla_autopilot_drive: weather locked to {self.weather_preset}")

        # ── TAB key (global, run_segment.py): debug fallback
        # (see _debug_toggle_autopilot) ───────────────────────────────────────
        self._tm_on          = False

        # ── Intro instruction sequence (sequence_end handoff) ────────────────
        # Fully-automated event: the handover target is the AUTOMATION, so
        # (like NVHA_04) the TM engages AFTER the last message's dwell ends,
        # not at its onset. `handoff: sequence_end` in the intro block is the
        # discriminator — ONLY nvla_02.yaml sets it, so `_intro_sequence_end`
        # is False for every other subclass (baseline manages its own intro
        # via its own per_frame + countdown), keeping them byte-identical.
        self._intro = IntroSequence(event_yaml, self.event_id)
        _intro_block = event_yaml.get("intro_messages") or {}
        self._intro_sequence_end = bool(
            self._intro.configured
            and self._intro.lock_driving
            and _intro_block.get("handoff") == "sequence_end")
        self._auto_engaged = False
        # "Plotting route to the destination..." is deferred to the drive
        # start when an intro sequence holds the car — both are centred
        # banners and would otherwise overlap. Fired at engage in per_frame.
        self._route_banner_pending = False

        if self.ENGAGE_ON_INIT and not self._intro_sequence_end:
            # Machine is steering from frame one — enables G29 ghost steering.
            # Deferred while an intro sequence holds the car (engaged at the
            # sequence end in per_frame).
            self._engage_autopilot()
        print("[runner] nvla_02: headlights OFF — press H to cycle (OFF/LOW/HIGH)")
        print("[runner] nvla_02: press F to toggle HUD | press F11 to toggle fullscreen")
        print("[runner] nvla_02: K overrides self-report wait and advances immediately")
        print("[runner] nvla_02: debug fallback — press TAB to toggle manual <-> TM autopilot")

        self.tlog = TelemetryLogger(self.event_id, telemetry_dir)

        self.sim_time_s     = 0.0
        self.loc            = None
        self.yaw_deg        = 0.0
        self.speed_mps      = 0.0
        self.real_speed_kmh = 0.0

        # ── Cosmetic route ────────────────────────────────────────────────────
        # The big centred route-preview popup and its M-key expanded twin were
        # removed 2026-08-03. `route_preview_duration_s` survives ONLY as the
        # dwell of the "Plotting route..." banner: without it
        # _banner_duration_s stays 0.0 and the banner is cleared in the same
        # frame it is set, i.e. never appears.
        self._route_banner_s = float(event_yaml.get("route_preview_duration_s", 5.0))
        self._eta_text = ""
        self._eta_min_shown = None      # last integer minute rendered
        self._eta_next_update_s = 0.0   # 2 Hz throttle — see _update_eta

        # ── Reroute state ─────────────────────────────────────────────────────────
        self._end_xy = None
        self._assumed_speed_kmh = float(event_yaml.get("route_assumed_speed_kmh", 30.0))
        self._reroute_cooldown_s = float(event_yaml.get("reroute_cooldown_s", 15.0))
        self._reroute_off_route_m = float(event_yaml.get("reroute_off_route_m", 80.0))
        self._last_reroute_s = 0.0
        self._reroute_banner_active = False
        self._reroute_banner_start_s = None
        self._reroute_banner_duration_s = 3.0

        # Trigger-bound voice lines from this event's voice manifest
        # (assets/audio/voice/nvla_02/manifest.json `one_shots`, 2026-08-06).
        # `rerouting` fires inside _trigger_reroute() — a GENUINE off-route
        # replan only, cooldown-gated upstream — and REPEATS once per real
        # reroute (unbounded; the repetition IS the frustration device, same
        # line as NVHA_04's per-revolution voice, deliberately the same clip).
        # It LAYERS with the existing on_reroute chime (SFX channel vs voice
        # channel) — owner design. `park_failing` fires once when the
        # PARK_BANNER_TEXT cue activates. None (no manifest — e.g. the
        # BASELINE subclass) = silent no-op, byte-identical to before.
        self._voice_rerouting = audio.voice_one_shot(self.event_id,
                                                    "rerouting")
        self._voice_park_failing = audio.voice_one_shot(self.event_id,
                                                        "park_failing")
        self._park_voice_fired = False

        # ── Generic timed banner (big cyan text) ─────────────────────────────
        self._banner_text = None
        self._banner_start_s = None
        self._banner_duration_s = 0.0

        # route_preview: false disables the cosmetic route entirely — and with
        # no route set, the off-route/reroute logic in per_frame never fires.
        self._route_preview = bool(event_yaml.get("route_preview", True))
        if self._route_preview and self._show_minimap and minimap.is_precomputed():
            ego_tf = self.vehicle.get_transform()
            target_len = float(event_yaml.get("route_length_m", 7500))
            # Walk the LANE GRAPH first — it honours the requested length
            # essentially always. The old polyline chainer is kept as a
            # fallback: it has no real connectivity model (it joins
            # precomputed lane-sections by endpoint proximity and
            # permanently bans any it rejects), so on Town11 it reaches a
            # 25 km target only ~60% of the time even with retargeting.
            route_xy, start_xy, end_xy = minimap.generate_lane_route(
                self._carla_map, ego_tf.location, ego_tf.rotation.yaw,
                target_len, seed=self._nav_seed,
                outward_bias=self._outward_bias,
            )
            source = "lane-graph"
            if minimap.compute_route_length(route_xy) < target_len * 0.5:
                dest = minimap.pick_distant_destination(
                    ego_tf.location.x, ego_tf.location.y,
                    ego_yaw_deg=ego_tf.rotation.yaw,
                )
                if dest:
                    route_xy, start_xy, end_xy = minimap.generate_route_to_destination(
                        ego_tf.location.x, ego_tf.location.y,
                        dest[0], dest[1],
                        ego_yaw_deg=ego_tf.rotation.yaw,
                        max_length_m=target_len,
                    )
                else:
                    route_xy, start_xy, end_xy = minimap.generate_cosmetic_route(
                        ego_tf.location.x, ego_tf.location.y,
                        target_length_m=target_len,
                        ego_yaw_deg=ego_tf.rotation.yaw,
                    )
                source = "polyline-fallback"
            if route_xy:
                minimap.set_route(route_xy, start_xy, end_xy)
                self._end_xy = end_xy
                route_len = minimap.compute_route_length(route_xy)
                self._route_total_m = route_len
                self._eta_min_shown = self._eta_minutes_for(route_len)
                self._eta_text = f"ETA: ~{self._eta_min_shown} min"
                if self._intro_sequence_end:
                    self._route_banner_pending = True
                else:
                    self._banner_text = "Plotting route to the destination..."
                    self._banner_duration_s = self._route_banner_s
                print(
                    f"[runner] nvla_02: cosmetic route generated ({source})  "
                    f"length={route_len:.0f}m  target={target_len:.0f}m  "
                    f"{self._eta_text}"
                    + ("  (banner deferred to drive start)"
                       if self._intro_sequence_end else "")
                )

    # ── helpers ────────────────────────────────────────────────────────────────────────────

    def toggle_autopilot_suspend(self, source="operator"):
        """Operator override seam (runner TAB key / dashboard button):
        flip between TM autopilot and manual control via the shared debug
        toggle. Refused while frozen awaiting the self-report:
        enable_constant_velocity(0,0,0) pins the car, so TM couldn't move
        it and the toggle would just look broken. The suspended flag (the
        runner's HUD banner) tracks the OPERATOR-caused manual state only —
        the designed park-cue disengage never sets it, and re-engagement
        by any path clears it (see _engage_autopilot)."""
        if self._state == self.STATE_PARKED_WAITING:
            print(f"[runner] {self.event_id}: autopilot toggle ignored — "
                  f"vehicle frozen awaiting self-report (use K to advance) "
                  f"(source={source})")
            return
        _debug_toggle_autopilot(
            self, self.event_id,
            tm_speed_pct_diff=self.tm_speed_pct_diff,
            tm_auto_lane_change=self.tm_auto_lane_change,
            via=f"autopilot toggle ({source})",
        )
        self.autopilot_suspended = (not self._tm_on
                                    and self._state == self.STATE_DRIVING)

    def _engage_autopilot(self):
        """Hand the wheel to the server-side Traffic Manager."""
        tm = self.client.get_trafficmanager()
        self.vehicle.set_autopilot(True, tm.get_port())
        tm.vehicle_percentage_speed_difference(self.vehicle, self.tm_speed_pct_diff)
        tm.auto_lane_change(self.vehicle, self.tm_auto_lane_change)
        # Machine is steering — enables G29 ghost steering.
        self.control_source = "autopilot"
        self._tm_on = True
        # TM driving again by ANY path (init, baseline countdown, L2
        # re-engage) ends an operator suspension.
        self.autopilot_suspended = False
        if self.ENGAGE_AUDIO_SLOT:
            from common import audio
            audio.play_slot(self.event_yaml, self.ENGAGE_AUDIO_SLOT,
                            default=self.ENGAGE_AUDIO_DEFAULT)
        print(
            f"[runner] nvla_02: TM autopilot enabled  "
            f"speed_diff={self.tm_speed_pct_diff:+.0f}%  "
            f"auto_lane_change={self.tm_auto_lane_change}"
        )

    def _freeze_vehicle(self):
        if self._velocity_frozen:
            return
        try:
            self.vehicle.enable_constant_velocity(carla.Vector3D(0, 0, 0))
            self._velocity_frozen = True
            print("[runner] nvla_02: vehicle frozen (enable_constant_velocity 0,0,0)")
        except Exception as e:
            print(f"[runner] nvla_02: freeze error: {e}")

    def _unfreeze_vehicle(self):
        if not self._velocity_frozen:
            return
        try:
            self.vehicle.disable_constant_velocity()
            self._velocity_frozen = False
            print("[runner] nvla_02: vehicle unfrozen (disable_constant_velocity)")
        except Exception as e:
            print(f"[runner] nvla_02: unfreeze error: {e}")

    def _disengage_for_parking(self):
        """Take the wheel back from the TM (at the cue, or on arrival)."""
        try:
            self.vehicle.set_autopilot(False)
            print("[runner] nvla_02: autopilot disabled for parking")
        except Exception as e:
            print(f"[runner] nvla_02: autopilot disable error: {e}")
        # Ghost steering releases; wheel falls back to normal (low-speed) FFB.
        self.control_source = "manual"
        self._tm_on = False  # keep the TAB-key debug toggle in sync

    def _activate_parking_cue(self):
        """Show the arrow — enter PARK_CUE. With DISENGAGE_ON_PARK_CUE the
        autopilot also cuts out here; otherwise the TM keeps driving (slowed,
        lane changes off) and per_frame disengages on arrival at the arrow."""
        if self.DISENGAGE_ON_PARK_CUE:
            self._disengage_for_parking()
        elif self._tm_on:
            try:
                tm = self.client.get_trafficmanager()
                tm.vehicle_percentage_speed_difference(
                    self.vehicle, self.PARK_APPROACH_SPEED_PCT_DIFF)
                tm.auto_lane_change(self.vehicle, False)
                print(
                    f"[runner] nvla_02: parking approach — TM slowed to "
                    f"{100 - self.PARK_APPROACH_SPEED_PCT_DIFF:.0f}% of limit, "
                    f"lane changes off"
                )
            except Exception as e:
                print(f"[runner] nvla_02: TM slow-down error: {e}")

        # Road-snapped point ahead — with nvla_02's 35 m default lookahead a
        # straight yaw projection often lands off-road on Town11's bends.
        px, py, road_z = _road_point_ahead(
            self.world, self.loc, self.yaw_deg, self._park_ahead_m)
        self._parking_pose = {
            "x": px,
            "y": py,
            "z": road_z,
            "radius": self._standstill_radius_m,
        }
        self._show_arrow = True
        self._state = self.STATE_PARK_CUE
        # The designed parking phase begins — whatever operator suspension
        # was active is over (manual/coast is now this event's normal state).
        self.autopilot_suspended = False
        if self.PARK_AUDIO_SLOT:
            audio.play_slot(self.event_yaml, self.PARK_AUDIO_SLOT,
                            default=self.PARK_AUDIO_DEFAULT)
        if self.PARK_BANNER_TEXT:
            self._banner_text = self.PARK_BANNER_TEXT
            self._banner_start_s = None
            self._banner_duration_s = 5.0
            # FINAL voice ("Autopilot is failing, parking at the green
            # zone"), ONCE, at the same latch that raises the banner — the
            # PARK_CUE state transition, not the per-frame banner draw.
            # Layers over the takeover_fail chime above (SFX channel vs
            # voice channel; voice ducks the rain bed). Explicit one-shot
            # gate on top of the state machine so a subclass or K-forced
            # re-entry can never repeat it. No manifest (BASELINE) = None
            # = silent, and a missing file is warned once + logged silent.
            if self._voice_park_failing and not self._park_voice_fired:
                self._park_voice_fired = True
                audible = (audio.duration(self._voice_park_failing)
                           is not None)
                audio.voice(self._voice_park_failing)
                print(f"[runner] nvla_02: voice one-shot 'park_failing' "
                      f"-> {self._voice_park_failing}"
                      + ("" if audible else "  [MISSING FILE - SILENT]"))
        print(
            f"[runner] nvla_02: parking arrow at "
            f"({self._parking_pose['x']:.1f}, {self._parking_pose['y']:.1f})  "
            f"radius={self._standstill_radius_m:.0f}m"
        )

    def _distance_to_parking(self):
        if self._parking_pose is None or self.loc is None:
            return float("inf")
        dx = self.loc.x - self._parking_pose["x"]
        dy = self.loc.y - self._parking_pose["y"]
        dz = self.loc.z - self._parking_pose["z"]
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    def _enter_parked_waiting(self):
        if self._state == self.STATE_PARKED_WAITING:
            return
        self._state = self.STATE_PARKED_WAITING
        self._show_arrow = False
        self._freeze_vehicle()
        # Arrival chime (see PARKED_AUDIO_SLOT above): the early-return at
        # the top is the once-latch — fires on the real un-parked -> parked
        # transition, covering every entry path (TM arrival at the arrow,
        # manual drive into the zone, operator K park-on-the-spot). A
        # missing sound degrades to one warning + silence (audio contract).
        if self.PARKED_AUDIO_SLOT:
            audio.play_slot(self.event_yaml, self.PARKED_AUDIO_SLOT,
                            default=self.PARKED_AUDIO_DEFAULT)
        self._self_report_activated = bool(_default_event_would_end(self.event_id))
        print("[runner] nvla_02: vehicle frozen — awaiting HMI self-report or K override")

    def _eta_minutes_for(self, remaining_m):
        """Whole minutes for a remaining distance at the configured assumed
        speed (60 km/h for NVLA — see route_assumed_speed_kmh). Floored at 1:
        'ETA: ~0 min' while still driving reads as a bug."""
        mps = max(1.0, self._assumed_speed_kmh / 3.6)
        return max(1, int(math.ceil(remaining_m / mps / 60.0)))

    def _update_eta(self):
        """Recompute the ETA from the distance still ahead on the cosmetic
        route.

        Clamped monotone non-increasing between reroutes. The route is a
        fiction the Traffic Manager never agreed to follow, so the raw
        nearest-point distance wobbles as the car drifts on and off it —
        and an ETA that ticks upward reads as broken rather than as a delay.
        """
        if not self._route_preview or self._route_total_m <= 0.0:
            return
        # remaining_route_m is a full O(N) scan of the route polyline (~5000
        # points for a 25 km route) — 2 Hz, not 60 Hz.
        if self.sim_time_s < self._eta_next_update_s:
            return
        self._eta_next_update_s = self.sim_time_s + ETA_UPDATE_PERIOD_S
        minutes = self._eta_minutes_for(
            minimap.remaining_route_m(self.loc.x, self.loc.y))
        if self._eta_min_shown is not None:
            minutes = min(minutes, self._eta_min_shown)
        if minutes != self._eta_min_shown:
            self._eta_min_shown = minutes
            self._eta_text = f"ETA: ~{minutes} min"

    def _trigger_reroute(self, sim_time_s):
        """Generate a new cosmetic route from here, toward the same endpoint.

        The remaining target shrinks with distance already covered, so a
        reroute cannot hand back a fresh full-length route and send the ETA
        jumping back up.
        """
        remaining_target = max(2000.0,
                               minimap.remaining_route_m(self.loc.x, self.loc.y))
        route_xy, start_xy, _ = minimap.generate_lane_route(
            self._carla_map, self.loc, self.yaw_deg, remaining_target,
            seed=self._nav_seed,
            outward_bias=self._outward_bias,
        )
        if not route_xy:
            route_xy, start_xy, _ = minimap.generate_route_to_destination(
                self.loc.x, self.loc.y,
                self._end_xy[0], self._end_xy[1],
                ego_yaw_deg=self.yaw_deg,
                max_length_m=remaining_target,
            )
        if not route_xy:
            return
        minimap.set_route(route_xy, start_xy, self._end_xy)
        route_len = minimap.compute_route_length(route_xy)
        self._route_total_m = route_len
        # Let the ETA re-seed downward from the new route, but never upward.
        self._eta_next_update_s = 0.0        # bypass the 2 Hz throttle once
        self._update_eta()
        from common import audio
        audio.play_slot(self.event_yaml, "on_reroute", default="recalculating")
        # Rerouting voice (owner requirement 2026-08-06): the SAME spoken
        # line as NVHA_04, once per GENUINE replan — this method is the
        # single funnel (off-route > reroute_off_route_m AND
        # reroute_cooldown_s elapsed, both gated by the caller), so the
        # voice inherits exactly that rate. It deliberately LAYERS with the
        # recalculating_dark chime above (different mixer channels; the
        # voice ducks the rain bed, the chime doesn't). The cosmetic
        # "Rerouting..." banner draw must NEVER get an audio call — it
        # renders every frame for 3 s.
        if self._voice_rerouting:
            audible = audio.duration(self._voice_rerouting) is not None
            audio.voice(self._voice_rerouting)
            print(f"[runner] nvla_02: voice one-shot 'rerouting' "
                  f"at t={sim_time_s:.1f}s"
                  + ("" if audible else "  [MISSING FILE - SILENT]"))
        self._reroute_banner_active = True
        self._reroute_banner_start_s = None
        self._last_reroute_s = sim_time_s
        print(
            f"[runner] nvla_02: REROUTING — off-route detected  "
            f"new_route_length={route_len:.0f}m  {self._eta_text}"
        )

    # ── per_frame ────────────────────────────────────────────────────────────────────────────

    def per_frame(self, sim_time_s, dt_s, keys, wheel_active=False):
        # F/F11: shared base helper (persists the HUD choice across events).
        self._update_hud_fullscreen_toggle(keys)

        # ── H key: cycle headlights ───────────────────────────────────────────────────
        h_down = keys[pygame.K_h]
        if h_down and not self._h_key_was_down:
            self._headlight_mode = _cycle_headlights(self.vehicle, self._headlight_mode)
        self._h_key_was_down = h_down

        # ego pose
        tf  = self.vehicle.get_transform()
        self.loc     = tf.location
        self.yaw_deg = tf.rotation.yaw
        vel = self.vehicle.get_velocity()
        self.speed_mps      = math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
        self.real_speed_kmh = 3.6 * self.speed_mps
        self.sim_time_s     = sim_time_s

        # ── Forward nav line (opt-in; see __init__) ────────────────────────────
        # FALLBACK ONLY in nvla_02. minimap.draw() prefers the cosmetic route
        # whenever one is installed, so this walker is normally maintained and
        # not drawn; it only becomes visible if route generation failed and
        # there is no route to show. Cheap to keep: wp.next() and get_waypoint
        # are client-side, so this costs CPU but no CARLA round-trips.
        if self._nav_path and self._show_minimap:
            minimap.update_path(
                self._carla_map, self.loc, self.yaw_deg,
                self.speed_mps, self.control.reverse, seed=self._nav_seed,
                outward_bias=self._outward_bias,
            )

        # ── Advance route progress (grey out traversed portion) ────────────────
        if self._show_minimap and minimap._route_polyline:
            minimap.update_route_progress(self.loc.x, self.loc.y)
            self._update_eta()

        # ── Off-route detection / auto-reroute ─────────────────────────────────
        if (self._state == self.STATE_DRIVING
                and self._end_xy is not None
                and minimap._route_polyline
                and sim_time_s - self._last_reroute_s > self._reroute_cooldown_s):
            if not minimap.is_on_route(self.loc.x, self.loc.y,
                                       tolerance_m=self._reroute_off_route_m):
                self._trigger_reroute(sim_time_s)

        # ── Reroute banner lifecycle ──────────────────────────────────────────────
        if self._reroute_banner_active:
            if self._reroute_banner_start_s is None:
                self._reroute_banner_start_s = sim_time_s
            if sim_time_s - self._reroute_banner_start_s >= self._reroute_banner_duration_s:
                self._reroute_banner_active = False

        # ── Generic banner lifecycle ─────────────────────────────────────────────
        if self._banner_text is not None:
            if self._banner_start_s is None:
                self._banner_start_s = sim_time_s
            if sim_time_s - self._banner_start_s >= self._banner_duration_s:
                self._banner_text = None
                self._banner_start_s = None

        k_down = keys[pygame.K_k]
        self._cached_tf = tf

        # While TM is off and the car isn't frozen, the operator drives:
        # keyboard here + the wheel via the runner's wheel.apply (which
        # resumes automatically once control_source is "manual").
        if not self._tm_on and self._state in (self.STATE_DRIVING,
                                               self.STATE_PARK_CUE):
            ego_mod.apply_keyboard_control_no_send(
                self.control, keys, wheel_active=wheel_active
            )

        # ── Intro instruction sequence (sequence_end handoff) ────────────────
        # Gated on _intro_sequence_end (only nvla_02 sets handoff:sequence_end),
        # so baseline and every other subclass skip this block untouched. While
        # the instructions show, HOLD the car — brake overwrite AFTER the input
        # merge above, control_source "manual" (TM not yet engaged, ghost wheel
        # stays released for a stationary car) — and PAUSE the drive timer
        # (intro_holding gates the STATE_DRIVING accrual below), so the freeze
        # (~17.1 s with the 2026-08-06 voiced clips; was ~27 s on fixed 5 s
        # dwells) consumes no drive time. When the last message's dwell ends,
        # engage the automation (the sequence_end handoff, like NVHA_04) and
        # fire the deferred route-preview popup at the drive start.
        intro_holding = False
        if self._intro_sequence_end and not self._auto_engaged:
            self._intro.update(sim_time_s)          # arm on frame 1 (lock)
            if self._intro.all_shown(sim_time_s):
                self._engage_autopilot()
                self._auto_engaged = True
                if self._route_banner_pending:
                    self._route_banner_pending = False
                    self._banner_text = "Plotting route to the destination..."
                    self._banner_start_s = None
                    self._banner_duration_s = self._route_banner_s
            else:
                intro_holding = True
                self.control_source = "manual"
                self.control.throttle = 0.0
                self.control.brake = 1.0
                self.control.steer = 0.0
                self.control.reverse = False

        if self._state == self.STATE_DRIVING:
            if not intro_holding:
                self._elapsed_s += dt_s
                time_left = self.duration_s - self._elapsed_s
                if time_left <= self._park_cue_s:
                    self._activate_parking_cue()
                elif k_down and not self._k_key_was_down:
                    print("[runner] nvla_02: K pressed — forcing parking cue")
                    self._activate_parking_cue()

        elif self._state == self.STATE_PARK_CUE:
            in_zone = self._distance_to_parking() <= self._standstill_radius_m
            if k_down and not self._k_key_was_down:
                # Operator escape: the TM is not steered toward the arrow
                # (NVLA never calls set_path), so a junction turn on the
                # approach can carry it away from the zone — K parks on the
                # spot instead of hanging the state.
                print("[runner] nvla_02: K pressed — operator override, "
                      "parking on the spot")
                if self._tm_on:
                    self._disengage_for_parking()
                self._enter_parked_waiting()
            elif self._tm_on and not self.DISENGAGE_ON_PARK_CUE:
                # BASELINE-style flow (nvla_02 too since 2026-08-11): the TM
                # drives all the way to the arrow — take the wheel back and
                # stop once inside the zone.
                if in_zone:
                    self._disengage_for_parking()
                    self._enter_parked_waiting()
            # Suspended while debug TM autopilot (O) is on: driving through
            # the arrow zone under TM must not freeze the moving car.
            elif not self._tm_on and in_zone:
                self._enter_parked_waiting()

        elif self._state == self.STATE_PARKED_WAITING:
            self.control.throttle = 0.0
            self.control.brake = 1.0
            self.control.steer = 0.0
            self.control.reverse = False

            now = time.monotonic()
            if now - self._last_poll_time >= 1.0:
                self._last_poll_time = now
                if not self._self_report_activated:
                    print(f"[runner] nvla_02: retrying self-report activation "
                          f"(previous attempt did not succeed)")
                    self._self_report_activated = bool(
                        _default_event_would_end(self.event_id))
                if check_self_report_submitted(self.event_id):
                    print(
                        f"[runner] nvla_02: self-report submitted for "
                        f"{self.event_id} — advancing"
                    )
                    self._unfreeze_vehicle()
                    self._complete = True

            if k_down and not self._k_key_was_down:
                print("[runner] nvla_02: K pressed — operator override, advancing")
                self._unfreeze_vehicle()
                self._complete = True

        self._k_key_was_down = k_down

        # LAST control write of the frame — after the keyboard merge above and
        # after the runner's wheel merge, and before the runner sends it.
        _govern_speed(self.control, self.real_speed_kmh, self._max_speed_kmh)

        self._render_camera_frame()
        self._render_hud()
        self._log_telemetry()

    # ── rendering ──────────────────────────────────────────────────────────────────────────

    def _render_camera_frame(self):
        if self.stream.surface is not None:
            self.display.blit(self.stream.surface, (0, 0))
        else:
            self.display.fill((5, 5, 15))

        if self._show_arrow and self._parking_pose is not None:
            if self._cached_tf is not None:
                class _TfProxy:
                    def __init__(self, tf):
                        self.last_transform = tf
                parking_arrow.draw(
                    self.display,
                    _TfProxy(self._cached_tf),
                    self._parking_pose,
                    self.width,
                    self.height,
                    camera_mod.ACTIVE_FOV,
                )

        # Banner messages are participant-facing and deliberately NOT gated
        # on the F HUD toggle (2026-08-11, owner request — F hides ONLY the
        # white top-left info text, in every quadrant).
        if self._state == self.STATE_PARKED_WAITING:
            text_banner.draw(self.display, "The scenario is complete, please wait for researchers")
        if self._reroute_banner_active:
            text_banner.draw(self.display, "Rerouting...", y_fraction=0.12)
        if self._banner_text is not None:
            text_banner.draw(self.display, self._banner_text, y_fraction=0.08)

        # Intro instruction banner (centre, y=0.18): participant-facing, so
        # shown regardless of the operator's F HUD toggle. Drawn here (under
        # the minimap, which _render_hud paints afterwards) so the top-right
        # map always stays on top. No-op once the sequence has finished, and
        # for every non-sequence_end event (baseline etc.).
        if (self._intro_sequence_end
                and self._intro.active_index(self.sim_time_s) is not None):
            self._intro.draw(self.display, self.sim_time_s)

    def _render_hud(self):
        elapsed_mins = int(self._elapsed_s) // 60
        elapsed_secs = int(self._elapsed_s) % 60

        if self._state == self.STATE_DRIVING:
            mode = ("AUTOPILOT ACTIVE" if self._tm_on
                    else "MANUAL (debug, TAB re-enables autopilot)")
            hud = [
                f"event: {self.event_id}",
                f"speed: {self.real_speed_kmh:5.1f} km/h   "
                f"pos: ({self.loc.x:6.1f}, {self.loc.y:6.1f})",
                f"elapsed: {elapsed_mins:02d}:{elapsed_secs:02d}",
                f"[H] headlights: {_HEADLIGHT_LABELS[self._headlight_mode]}",
                f"{mode} — [K] park | [TAB] autopilot | [F] HUD | [F11] fullscreen",
            ]
        else:
            hud = [
                f"event: {self.event_id}",
                f"[H] headlights: {_HEADLIGHT_LABELS[self._headlight_mode]}",
                "[K] operator override — advance immediately",
                "[F] HUD | [F11] fullscreen",
            ]

        _draw_hud(self.display, self.font, hud, visible=self._hud_visible)

        # Minimap stays visible even when the HUD is hidden with F. One view
        # only — the same heading-up panel nvla_01 draws (the centred popup
        # and its M-key twin were removed 2026-08-03). The LINE differs: this
        # event has a cosmetic route installed, so draw() renders that rather
        # than the forward walker (2026-08-06).
        if self._show_minimap:
            minimap.draw(self.display, self.loc.x, self.loc.y,
                         self.yaw_deg, self.width, self.height)
            if self._eta_text:
                minimap.draw_eta(self.display, self._eta_text,
                                 self.width, self.height)

        self._draw_speed_dial()

    def _draw_speed_dial(self):
        _render_speed_dial(self)

    def _hud_eta_text(self):
        return self._eta_text if self._show_minimap else ""

    # ── telemetry / teardown ───────────────────────────────────────────────────────────────

    def _log_telemetry(self):
        self.tlog.log_frame(
            sim_time_s=self.sim_time_s,
            real_speed_kmh=self.real_speed_kmh,
            displayed_speed_kmh="",
            band="", streak_count=0, coin_count=0,
            ego_x=self.loc.x, ego_y=self.loc.y, ego_z=self.loc.z,
            ego_yaw=self.yaw_deg,
            throttle=self.control.throttle,
            brake=self.control.brake,
            steer=self.control.steer,
            event_id=self.event_id,
            lap_number=0,
        )

    def teardown(self):
        # Always unfreeze and disable autopilot on the way out.
        self._unfreeze_vehicle()
        minimap.clear_route()
        # Both live in minimap's MODULE-level state — a leftover line would
        # ghost into the next event, including BASELINE's, which never touch
        # the minimap's route/path state at all. Read the branch-chooser
        # counters before clear_path() resets them (see nvla_01's teardown).
        if self._nav_path:
            print(f"[runner] nvla_02: nav walker {minimap.path_stats()}")
        minimap.clear_path()
        try:
            self.vehicle.set_autopilot(False)
            print("[runner] nvla_02: TM autopilot disabled")
        except Exception as e:
            print(f"  (autopilot disable error: {e})")
        try:
            self.tlog.close()
        except Exception as e:
            print(f"  (telemetry close error: {e})")
        print(
            f"[runner] nvla_02 teardown: elapsed={self._elapsed_s:.1f}s "
            f"final_state={self._state} "
            f"headlights_final={_HEADLIGHT_LABELS[self._headlight_mode]}"
        )
        return {
            "elapsed_s": self._elapsed_s,
            "final_state": self._state,
            "headlight_mode_at_end": self._headlight_mode,
            "headlight_label_at_end": _HEADLIGHT_LABELS[self._headlight_mode],
        }
