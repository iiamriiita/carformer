"""
base.py — EventHandler base class, registry, and shared helpers.

Every event in the study (familiarization, speed-sweet-spot, lane-centering,
…) is realised as a subclass of EventHandler. The runner is generic; it
spawns the ego/camera/pygame window once and then hands control to one
handler instance per event. Subclasses live under common/events/, organised
as:

    common/events/<name>.py             — handlers shared across quadrants
    common/events/<quadrant>/<name>.py  — quadrant-specific handlers

Each handler module ends with `@register("<name>")` on its class so the
HANDLERS map below is populated at import time. The runner imports
common.events once, which imports all submodules, which run their
decorators.

This file also owns the shared per-frame helpers that every drive-style
event needs identically — currently the lap detector (middle-quarter
gated) and the parking-flow state machine. Handlers compose these; they
don't re-implement them.
"""

import math
import time

import pygame


# ---- Visibility-gate thresholds for the parking-approach overlays. -------
PARKING_TEXT_RANGE_M = 100.0
PARKING_ARROW_RANGE_M = 50.0
PARKING_APPROACH_LANE_HALF_WIDTH_M = 5.0
PARK_TEXT_Y_FRACTION = 0.08

# ---- Parking-flow state-machine thresholds. ------------------------------
STOP_SPEED_MPS = 0.1
STOP_DURATION_S = 0.3
RESUME_SPEED_MPS = 1.0
DEFAULT_PARKING_SUCCESS_TEXT = "The scenario is complete, please wait for researchers"
DEFAULT_COMPLETION_TEXT = "Congratulations on completing your challenge!"

# ---- Lap-detection thresholds. -------------------------------------------
NEAR_END_TAIL = 3
NEAR_START_HEAD = 3

# ---- Session-scope HUD visibility (2026-08-11, owner). --------------------
# The F toggle persists ACROSS events: a fresh handler starts with whatever
# the operator last chose, instead of the white text popping back at every
# event boundary. Written only by _update_hud_fullscreen_toggle.
# Starts HIDDEN (owner, same day): the white info text is operator debug
# output — a participant session must not open with it on screen. Press F
# to show it.
_hud_visible_session = False

# ---- Streak burst banner duration (PVHA_02+). ----------------------------
STREAK_BURST_DURATION_S = 2.0

# ---- Streak arming gate (PVHA_02/03/04, 2026-08-17). ----------------------
# The tracker arms only after the intro has fully finished AND the car
# has sustained this speed for this long (see _maybe_arm_streak in
# manual_drive.py) — nothing accrues while the instructions play.
STREAK_ARM_SPEED_KMH = 2.0
STREAK_ARM_HOLD_S = 0.5

# ===== Handler registry ===================================================

HANDLERS = {}   # name -> EventHandler subclass


def register(name):
    """Decorator: registers a handler class under `name` in HANDLERS."""
    def decorator(cls):
        if name in HANDLERS:
            raise ValueError(
                f"Duplicate handler registration for {name!r}: "
                f"existing={HANDLERS[name]!r}, new={cls!r}"
            )
        HANDLERS[name] = cls
        return cls
    return decorator


def get_handler(name):
    """Look up a registered handler class by name. Raises KeyError with
    a list of known handlers if not found."""
    if name not in HANDLERS:
        raise KeyError(
            f"Unknown event handler: {name!r}. "
            f"Known handlers: {sorted(HANDLERS)}"
        )
    return HANDLERS[name]


# ===== Shared per-frame helpers ===========================================

def nearest_waypoint_idx(loc_x, loc_y, waypoints):
    """Index of the waypoint closest to (loc_x, loc_y) by L2 distance."""
    best = 0
    best_d2 = float("inf")
    for i, wp in enumerate(waypoints):
        dx = wp["x"] - loc_x
        dy = wp["y"] - loc_y
        d2 = dx * dx + dy * dy
        if d2 < best_d2:
            best_d2 = d2
            best = i
    return best


def check_self_report_submitted(event_id, base_url=None):
    """Always False: there is no in-car questionnaire interface. Handlers
    advance by K / key press or by driving off instead."""
    return False


class LapDetector:
    """Tracks lap progress along a recorded route, with the middle-quarter
    gate that prevents phantom lap-completions when an event starts with
    the ego near the route's tail.
    """

    def __init__(self, route_pts, laps_required):
        self.route_pts = route_pts
        self.laps_required = int(laps_required)
        self.n_waypoints = len(route_pts)
        self.current_lap = 1
        self.furthest_idx_this_lap = 0
        self.near_end_threshold = max(0, self.n_waypoints - NEAR_END_TAIL)
        self.near_start_threshold = NEAR_START_HEAD - 1
        self.near_middle_lo = self.n_waypoints // 4
        self.near_middle_hi = (3 * self.n_waypoints) // 4
        self.visited_middle_this_lap = False
        self.nearest_idx = 0

    def update(self, loc_x, loc_y):
        """Returns True ONLY on the frame a lap completes."""
        if self.n_waypoints < 4:
            return False
        self.nearest_idx = nearest_waypoint_idx(loc_x, loc_y, self.route_pts)
        if self.nearest_idx > self.furthest_idx_this_lap:
            self.furthest_idx_this_lap = self.nearest_idx
        if self.near_middle_lo <= self.nearest_idx <= self.near_middle_hi:
            self.visited_middle_this_lap = True
        if (self.visited_middle_this_lap
                and self.furthest_idx_this_lap >= self.near_end_threshold
                and self.nearest_idx <= self.near_start_threshold
                and self.current_lap < self.laps_required):
            self.current_lap += 1
            self.furthest_idx_this_lap = self.nearest_idx
            self.visited_middle_this_lap = False
            return True
        return False

    @property
    def on_final_lap(self):
        return self.current_lap >= self.laps_required


class ParkingFlow:
    """Parking-zone state machine: approaching -> in_zone -> stopped -> resumed."""

    def __init__(self, parking, end_trigger, event_id,
                 on_event_would_end=None):
        self.parking = parking
        self.parking_zone_radius = float(parking.get("radius", 5.0))
        self.use_state_machine = (end_trigger or {}).get("type") == "parking_zone"
        self.event_id = event_id
        self._on_event_would_end = on_event_would_end or _default_event_would_end
        self.state = "approaching"
        self.stop_since = None
        self._last_poll_time = 0.0
        # Tracks whether the activation POST has actually succeeded — it
        # used to fire exactly once, on the in_zone->stopped transition,
        # with no retry: a single dropped request (Flask cold-starting, a
        # network hiccup) meant the self-report page never appeared for
        # the rest of the event, with only a console line to show for it.
        # Now the "stopped" poll loop below retries once/sec until it lands.
        self._activated = False

    def _check_self_report_submitted(self):
        """Delegate to the module-level helper."""
        return check_self_report_submitted(self.event_id)

    def update(self, dist_to_parking, speed_mps):
        """Returns True on the frame the state transitions to 'resumed'."""
        if not self.use_state_machine:
            return False
        in_zone = dist_to_parking <= self.parking_zone_radius
        now = time.monotonic()
        if self.state == "approaching":
            if in_zone:
                self.state = "in_zone"
        elif self.state == "in_zone":
            if not in_zone:
                self.state = "approaching"
                self.stop_since = None
            elif speed_mps <= STOP_SPEED_MPS:
                if self.stop_since is None:
                    self.stop_since = now
                elif (now - self.stop_since) >= STOP_DURATION_S:
                    self.state = "stopped"
                    from common import audio
                    audio.play("parking_success")
                    self._activated = bool(self._on_event_would_end(self.event_id))
            else:
                self.stop_since = None
        elif self.state == "stopped":
            # Poll once per second via the module-level helper. While the
            # activation POST hasn't succeeded yet, retry it on the same
            # cadence instead of leaving the participant stuck with no
            # self-report ever shown.
            if now - self._last_poll_time >= 1.0:
                self._last_poll_time = now
                if not self._activated:
                    print(f"[runner] {self.event_id}: retrying self-report "
                          f"activation (previous attempt did not succeed)")
                    self._activated = bool(self._on_event_would_end(self.event_id))
                if self._check_self_report_submitted():
                    print(f"[runner] Self-report submitted for {self.event_id}. Advancing event.")
                    return True
            if speed_mps >= RESUME_SPEED_MPS:
                return True
        return False


def _default_event_would_end(event_id, base_url=None):
    """Log that the car is parked at the end of an event. Returns True so
    callers do not retry."""
    print(f"[runner] event_would_end_here {event_id} "
          f"(parked; press K or drive off to advance)")
    return True


# ===== EventHandler base class ============================================

class EventHandler:
    """Base class. One handler instance per event run. Lifecycle:

        __init__        — called when entering the event
        handle_event()  — runner forwards each non-quit pygame event
        per_frame()     — called once per pygame tick
        is_complete()   — checked once per tick; True advances to next event
        teardown()      — called once when event ends (success OR quit)

    Prewarm protocol (optional, for zero-freeze inter-event handoff):
        The runner injects three attributes onto each handler before its
        loop starts:
            _next_handler_cls   — class of the following handler (or None)
            _next_event_yaml    — event YAML dict for the next event (or None)
            _next_base_kwargs   — shared constructor kwargs (world, vehicle, …)
        A subclass that wants to prewarm calls:
            self.prewarm_next(self._next_handler_cls, next_full_kwargs)
        from inside per_frame() when it decides the time is right.
        The runner reads self._prewarmed_next after teardown() and uses it
        directly instead of constructing the next handler cold.

    control_source (ghost-drive contract):
        Who is steering the vehicle right now: "manual" (participant) or
        "autopilot"/"scripted" (machine). Handlers running any automation
        set this to a non-"manual" value for exactly the phases where the
        machine steers, and back to "manual" when the participant regains
        (or nobody has) control. The runner mirrors it into
        /scenario/vehicle_status each frame and suppresses wheel input
        while it is non-"manual"; the carla_wheel_control node uses it to
        drive the G29 ghost-steering servo.
    """

    control_source = "manual"

    # Operator autopilot override (TAB / dashboard "Toggle Autopilot"):
    # automated handlers opt in by setting this class attr True and reading
    # self.autopilot_suspended at their driving dispatch. Handlers whose
    # automation isn't a simple flag (PVLA_02's takeover mixin, NVLA's
    # Traffic Manager events) override toggle_autopilot_suspend() instead.
    supports_autopilot_toggle = False

    def __init__(self, event_yaml, route, world, vehicle, stream,
                 display, width, height, font, control, clock,
                 telemetry_dir, font_face=None, client=None, context=None):
        self.event_yaml   = event_yaml
        self.event_id     = event_yaml["id"]
        self.route        = route
        self.world        = world
        self.client       = client
        # QuadrantContext (common/quadrant_context.py) — quadrant-scope
        # services shared across the session's events. None unless the
        # subclass forwards it from base_kwargs.
        self.context      = context
        self.vehicle      = vehicle
        self.stream       = stream
        self.display      = display
        self.width        = width
        self.height       = height
        self.font         = font
        self.font_face    = font_face
        self.control      = control
        self.clock        = clock
        self.telemetry_dir = telemetry_dir
        self._quit_requested = False
        self._complete       = False
        # Operator autopilot override state (see supports_autopilot_toggle).
        # False = automation drives normally. True = the handler's automated
        # driving is suspended and manual keyboard/wheel input steers the car
        # so the operator can free a stuck vehicle. Always False for events
        # without automated driving.
        self.autopilot_suspended = False
        # Filled by prewarm_next(); runner reads after is_complete().
        self._prewarmed_next = None
        # Injected by runner before loop starts (see run_segment.py).
        self._next_handler_cls  = None
        self._next_event_yaml   = None
        self._next_base_kwargs  = None
        # F/F11 HUD + fullscreen toggle (see _update_hud_fullscreen_toggle).
        # Shared here so every handler gets the same state for free; each
        # handler's own _render_hud gates ITS top-left metrics-text block on
        # self._hud_visible (everything else — banners, minimap, arrows,
        # overlays — is unaffected). Seeded from the session-scope flag so a
        # hide survives event boundaries (fresh instances included).
        self._hud_visible       = _hud_visible_session
        self._f_key_was_down    = False
        self._f11_key_was_down  = False

    # ── prewarm ───────────────────────────────────────────────────────────

    def prewarm_next(self, handler_cls, kwargs: dict):
        """
        Construct the next handler now, while this handler's frame loop
        is still running. All expensive RPCs in the next handler's __init__
        (set_autopilot, get_trafficmanager, weather apply, etc.) execute
        here — the pygame loop keeps ticking so there is no freeze.

        The runner checks self._prewarmed_next after is_complete() and
        uses it directly instead of constructing a new handler cold.

        Idempotent — only constructs once even if called on multiple frames.
        Silently falls back to cold construction if prewarm raises.
        """
        if self._prewarmed_next is None:
            print(f"[runner] prewarming next handler: {handler_cls.__name__}")
            try:
                self._prewarmed_next = handler_cls(**kwargs)
                print(f"[runner] prewarm complete: {handler_cls.__name__}")
            except Exception as e:
                print(f"[runner] prewarm FAILED ({handler_cls.__name__}): {e}")
                # Leave _prewarmed_next as None — runner falls back to cold init.

    # ── completion / quit ─────────────────────────────────────────────────

    def is_complete(self):
        return self._complete

    def request_quit(self):
        self._quit_requested = True

    def should_quit(self):
        return self._quit_requested

    def toggle_autopilot_suspend(self, source="operator"):
        """Operator override seam: suspend/resume this event's automated
        driving so a stuck car can be reversed and steered free manually.
        The runner routes both the TAB key and the dashboard's operator
        button here. Events without automated driving ignore it (default).
        End-of-event parked/questionnaire brake-holds and intro locks keep
        priority over a suspension — those states are never "stuck"."""
        if not self.supports_autopilot_toggle:
            print(f"[runner] {self.event_id}: autopilot toggle ignored "
                  f"(no automated driving in this event) (source={source})")
            return
        self.autopilot_suspended = not self.autopilot_suspended
        if not self.autopilot_suspended:
            # Never hand the car back to automation with a stale reverse /
            # hand_brake left over from the operator's manual rescue.
            self.control.reverse = False
            self.control.hand_brake = False
        state = "SUSPENDED" if self.autopilot_suspended else "RESUMED"
        print(f"[runner] {self.event_id}: autopilot {state} "
              f"(source={source})")

    def _update_hud_fullscreen_toggle(self, keys):
        """F: toggle visibility of the top-left white vehicle/scenario
        metrics HUD text ONLY — banners, minimap, arrows, and every other
        overlay are unaffected. F11: toggle pygame fullscreen. Call once
        per frame from per_frame(); each handler's own _render_hud (or
        equivalent) must gate its top-left metrics-text draw call on
        self._hud_visible — this method only owns the key edge-detection
        and the flag itself, not the rendering."""
        global _hud_visible_session
        f_down = keys[pygame.K_f]
        if f_down and not self._f_key_was_down:
            self._hud_visible = not self._hud_visible
            _hud_visible_session = self._hud_visible
            state_str = "visible" if self._hud_visible else "hidden"
            print(f"[runner] {self.event_id}: HUD {state_str}")
        self._f_key_was_down = f_down

        f11_down = keys[pygame.K_F11]
        if f11_down and not self._f11_key_was_down:
            pygame.display.toggle_fullscreen()
            print(f"[runner] {self.event_id}: fullscreen toggled")
        self._f11_key_was_down = f11_down

    def _set_control_source(self, value, reason):
        """Flip the ghost-drive contract field (see class docstring), with a
        one-shot diagnostic on each transition. Idempotent per frame."""
        if self.control_source == value:
            return
        self.control_source = value
        print(f"[runner] {self.event_id}: control_source -> {value} "
              f"({reason})")

    # ── event routing ─────────────────────────────────────────────────────

    def handle_event(self, ev):
        """Default: R toggles reverse. Subclasses can override or extend."""
        if ev.type == pygame.KEYDOWN and ev.key == pygame.K_r:
            self.control.reverse = not self.control.reverse

    def per_frame(self, sim_time_s, dt_s, keys, wheel_active=False):
        raise NotImplementedError(
            f"{type(self).__name__}.per_frame() not implemented"
        )

    def teardown(self):
        """Returns a dict of per-event summary stats. Default no-op."""
        return {}


# ===== Public surface =====================================================

__all__ = [
    # Constants
    "PARKING_TEXT_RANGE_M", "PARKING_ARROW_RANGE_M",
    "PARKING_APPROACH_LANE_HALF_WIDTH_M", "PARK_TEXT_Y_FRACTION",
    "STOP_SPEED_MPS", "STOP_DURATION_S", "RESUME_SPEED_MPS",
    "DEFAULT_PARKING_SUCCESS_TEXT", "DEFAULT_COMPLETION_TEXT",
    "NEAR_END_TAIL", "NEAR_START_HEAD", "STREAK_BURST_DURATION_S",
    "STREAK_ARM_SPEED_KMH", "STREAK_ARM_HOLD_S",
    # Registry
    "HANDLERS", "register", "get_handler",
    # Helpers
    "nearest_waypoint_idx", "LapDetector", "ParkingFlow",
    "check_self_report_submitted",
    # Base class
    "EventHandler",
]
