"""
manual_drive.py — Familiarization-drive event handler.

Implements the PVHA_01 behaviour, generalised so any quadrant's
"drive the loop manually and park" event uses it. Overlays + thresholds
are read from the event YAML's overlays_config; visibility rules are
coded into per_frame.

This handler also serves as the BASE for any other manual-drive variant
that adds scoring on top (e.g. SpeedSweetSpotHandler in
common/events/pvha/speed_sweet_spot.py). Subclasses override the hooks
`_update_event_specific`, `_draw_overlay`, `_in_completion_window`, and
the `_*_for_log` telemetry accessors as needed.

Supported overlays (drawn if listed in event.overlays):
  - lane_edges            (always-on)
  - speed_limit_sign      (always-on)
  - parking_banner        (range-gated, FINAL LAP ONLY, swaps to success
                            text inside the parking zone)
  - parking_arrow         (range-gated, FINAL LAP ONLY)
  - intro_messages        (timed banner sequence, armed by the first
                            throttle press; needs the YAML's top-level
                            `intro_messages:` block — no block, no-op)

Overlays in the YAML that this handler doesn't recognise produce a
one-shot "not supported" warning and are skipped.
"""

import math

import pygame

from common import ego as ego_mod
from common import camera as camera_mod
from common.telemetry import TelemetryLogger
from common.intro_sequence import IntroSequence
# Re-exported: the transition-gap knob moved to common/intro_sequence.py
# with the extracted IntroSequence (2026-07-28); existing subclass imports
# (speed_sweet_spot_automated, victory_lap) keep resolving it from here.
from common.intro_sequence import INTRO_TRANSITION_GAP_S  # noqa: F401
from common.overlays import lane_edges
from common.overlays import parking_arrow
from common.overlays import speed_limit_sign
from common.overlays import text_banner
from common.overlays import minimap
from . import hud_panel

from .base import (
    EventHandler, LapDetector, ParkingFlow, register,
    PARKING_TEXT_RANGE_M, PARKING_ARROW_RANGE_M,
    PARKING_APPROACH_LANE_HALF_WIDTH_M, PARK_TEXT_Y_FRACTION,
    DEFAULT_PARKING_SUCCESS_TEXT,
    STREAK_ARM_SPEED_KMH, STREAK_ARM_HOLD_S,
)

# PVHA side-icon column at 2x (owner request 2026-08-17). The sign
# module's own DEFAULT_DIAMETER stays 90 because PVLA and BASELINE draw
# it at the original size; the PVHA chain passes these explicitly.
# Absolute px, never width fractions (32:9 recording screen).
SIGN_DIAMETER_PX = 180
SIGN_STACK_GAP_PX = 20


@register("manual_drive")
class ManualDriveHandler(EventHandler):
    """Manual keyboard/wheel driving + the parking-completion lifecycle.

    Designed so subclasses inherit ALL of the above and only add their
    own gamification on top. See SpeedSweetSpotHandler for the canonical
    extension pattern.
    """

    def __init__(self, event_yaml, route, world, vehicle, stream,
                 display, width, height, font, control, clock,
                 telemetry_dir, font_face=None, client=None, **_):
        # client is forwarded from run_segment's base_kwargs (needed by
        # NVLA and future quadrants that use the CARLA client directly).
        # **_ absorbs any other future base_kwargs additions gracefully.
        super().__init__(event_yaml, route, world, vehicle, stream,
                         display, width, height, font, control, clock,
                         telemetry_dir, font_face, client=client)
        self.parking = route["parking"]
        self.overlays = list(event_yaml.get("overlays") or [])
        self.overlays_config = event_yaml.get("overlays_config") or {}
        self.end_trigger = event_yaml.get("end_trigger") or {}
        # Advance mode at the parking handoff (end_trigger.advance):
        #   "drive_off"  (DEFAULT, key absent) — resume by driving off,
        #                today's behaviour, unchanged for every event that
        #                doesn't opt in.
        #   "key_press"  — the car is HELD at the spot (brake overwrite; no
        #                hand_brake, per the §17.4 leak warning) and any
        #                non-quit key advances via _handoff_confirmed();
        #                the HMI questionnaire-submit will call the same
        #                seam later.
        self._advance_mode = self.end_trigger.get("advance") or "drive_off"
        self.laps_required = int(event_yaml.get("laps_required", 1))
        self.unsupported_warned = set()

        self._show_minimap = bool(event_yaml.get("minimap", False))
        if self._show_minimap and not minimap.is_precomputed():
            n_seg = minimap.precompute(world)
            print(f"[runner] {self.event_id}: minimap precomputed: {n_seg} road segments")

        if self._show_minimap:
            route_points = route.get("route") or []
            route_xy = [(float(p["x"]), float(p["y"]))
                        for p in route_points
                        if isinstance(p, dict) and "x" in p and "y" in p]
            if route_xy:
                minimap.set_route(route_xy, route_xy[0], route_xy[-1])
                print(f"[runner] {self.event_id}: blue route added to minimap "
                      f"({len(route_xy)} points)")
            if self.end_trigger.get("type") == "parking_zone":
                minimap.set_parking_marker(
                    float(self.parking["x"]), float(self.parking["y"])
                )

        # Shared helpers — lap counter + parking lifecycle.
        self.lap_detector = LapDetector(
            route.get("route") or [], self.laps_required,
        )
        self.parking_flow = ParkingFlow(
            self.parking, self.end_trigger, self.event_id,
        )

        # Timed intro-message sequence (YAML top-level `intro_messages:`
        # block). Extracted to common/intro_sequence.py:IntroSequence
        # (2026-07-28); this handler delegates — semantics unchanged
        # (Scenarios/CLAUDE.md §20/§21.1/§22): throttle-armed by default,
        # lock_driving arms on the event's FIRST FRAME and control-locks
        # (brake overwrite) until the ONSET of the LAST message
        # (+ unlock_delay_s); the last message still renders its full
        # dwell while the participant is already free to drive. NOT the
        # PauseController: sim time ticks, telemetry logs, the world runs,
        # and no quadrant-timer pause hook is called (NVHA's countdown
        # keeps burning during its intro lock — deliberate asymmetry vs
        # its questionnaire pauses). Without the YAML block every call is
        # a complete no-op (subclasses unaffected). PVHA_04/05 re-arm the
        # same pipeline for their practice end-messages via
        # self._intro.rearm(...).
        self._intro = IntroSequence(event_yaml, self.event_id)

        # Per-event telemetry CSV. Closed in teardown().
        self.tlog = TelemetryLogger(self.event_id, telemetry_dir)

        # Per-frame transient state, populated by per_frame each tick.
        # Initialised so any pre-first-frame access (defensive) is safe.
        self.sim_time_s = 0.0
        self.loc = None
        self.yaw_deg = 0.0
        self.speed_mps = 0.0
        self.real_speed_kmh = 0.0
        self.behind_dist = 0.0
        self.cross_dist = 0.0
        self.on_approach_lane = False
        self.dist_to_parking = float("inf")
        # Sustained-motion timer for the streak arming gate (see
        # _maybe_arm_streak; only meaningful on handlers that carry a
        # StreakTracker and call require_arming()).
        self._streak_launch_started = None

    # ----- main per-frame loop -------------------------------------------

    def per_frame(self, sim_time_s, dt_s, keys, wheel_active=False):
        # 0. F: toggle top-left metrics HUD text | F11: toggle fullscreen.
        self._update_hud_fullscreen_toggle(keys)

        # 1. Apply keyboard control (no vehicle.apply_control call here).
        #    The runner's frame loop calls wheel.apply(control) first, then
        #    per_frame(), then vehicle.apply_control(control) — so keyboard
        #    and wheel values are merged before a single apply_control send.
        #    wheel_active=True suppresses keyboard steer so the wheel value
        #    is not overwritten; throttle/brake keys still work in parallel.
        #    Automated subclasses (e.g. PVHA_04) return False from
        #    _uses_manual_control() to skip this entirely.
        if self._uses_manual_control():
            ego_mod.apply_keyboard_control_no_send(
                self.control, keys, wheel_active=wheel_active
            )

        # 1b. Arm the intro-message sequence. lock_driving mode arms on the
        #     event's FIRST FRAME (throttle ignored); otherwise on the
        #     FIRST throttle press, read AFTER the keyboard merge above so
        #     one check covers wheel and keyboard alike (the runner applied
        #     wheel pedal input BEFORE per_frame). Once armed, the schedule
        #     runs on sim time (stopping mid-sequence does not pause it).
        self._intro.update(sim_time_s, self.control.throttle)

        # 1c. Intro control lock: overwrite the shared control after the
        #     input merge every locked frame (throttle 0 / brake 1 / steer
        #     0 — the §17.4 pattern, no hand_brake). Unlocks at the ONSET
        #     of the final message (+ unlock_delay_s); that message still
        #     shows its full dwell while the participant drives. The
        #     helper prints the one-shot unlock log line on this call.
        if self._intro.lock_engaged(sim_time_s):
            self.control.throttle = 0.0
            self.control.brake = 1.0
            self.control.steer = 0.0

        # 2. Read ego pose + sim time. One RPC each; same cadence as the
        #    pre-refactor inline implementation.
        tf = self.vehicle.get_transform()
        self.loc = tf.location
        self.yaw_deg = tf.rotation.yaw
        vel = self.vehicle.get_velocity()
        self.speed_mps = math.sqrt(vel.x ** 2 + vel.y ** 2 + vel.z ** 2)
        self.real_speed_kmh = 3.6 * self.speed_mps
        self.sim_time_s = sim_time_s

        if self._show_minimap:
            minimap.update_route_progress(self.loc.x, self.loc.y)

        # 3. Parking-relative geometry.
        parking_yaw_rad = math.radians(self.parking["yaw"])
        fwd_x = math.cos(parking_yaw_rad)
        fwd_y = math.sin(parking_yaw_rad)
        dx = self.loc.x - self.parking["x"]
        dy = self.loc.y - self.parking["y"]
        self.behind_dist = -(dx * fwd_x + dy * fwd_y)
        self.cross_dist = abs(dx * fwd_y - dy * fwd_x)
        self.on_approach_lane = (
            self.cross_dist <= PARKING_APPROACH_LANE_HALF_WIDTH_M
        )
        self.dist_to_parking = math.hypot(dx, dy)

        # 4. Lap detection (shared helper; emits its own log line on increment).
        if self.lap_detector.update(self.loc.x, self.loc.y):
            print(f"[runner] lap_completed {self.event_id} "
                  f"lap={self.lap_detector.current_lap}/{self.laps_required}")

        # 5. Subclass hook: update any event-specific scoring state
        #    (speed deception + streak tracker for SpeedSweetSpot).
        self._update_event_specific()

        # 6. Parking state machine. Returns True the moment state
        #    transitions to "resumed" (driver drives off after stopping) OR
        #    the HMI submitted-poll fires while stopped.
        #    Only update the parking flow on the final lap and after we have
        #    visited the middle of the route, to prevent premature transitions
        #    when starting an event while already parked at the parking spot.
        #    The intro-lock guard is belt-and-braces on top of the
        #    visited-middle gate: a chained event held AT the spot for the
        #    whole instruction lock must never touch its end machinery.
        if (self.lap_detector.on_final_lap
                and self.lap_detector.visited_middle_this_lap
                and not self._intro_lock_engaged(sim_time_s)):
            # key_press mode: once stopped, feed the flow speed 0 so its
            # resume-by-movement branch is STRUCTURALLY unreachable (an NPC
            # bump / physics jitter past 1 m/s must never advance a parked
            # questionnaire) — a True can then only be the HMI
            # submitted-poll. Real speed is still passed before "stopped"
            # (the stop detection needs it).
            speed_for_flow = self.speed_mps
            if (self._advance_mode == "key_press"
                    and self.parking_flow.state == "stopped"):
                speed_for_flow = 0.0
            if self.parking_flow.update(self.dist_to_parking, speed_for_flow):
                if self._advance_mode == "key_press":
                    self._handoff_confirmed("hmi")
                else:
                    self._complete = True

        # 6b. key_press hold: once stopped at the spot, keep the car held
        #     by overwriting the shared control after the input merge (the
        #     runner sends it once after per_frame). No hand_brake — the
        #     runner reuses one control object across chained events
        #     (§17.4 leak warning).
        if (self._advance_mode == "key_press"
                and self.parking_flow.state == "stopped"
                and not self._complete):
            self.control.throttle = 0.0
            self.control.brake = 1.0
            self.control.steer = 0.0

        # 7. Render: camera frame, overlays, HUD.
        self._render_camera_frame()
        for ov_name in self.overlays:
            # Bottom HUD panel (quadrant `hud:` block) absorbs the corner
            # widgets — sign, dial/speedometer, lap/streak/coin counters —
            # and is drawn once AFTER the loop so AR overlays never cover it.
            if hud_panel.skip_in_overlay_loop(ov_name):
                continue
            self._draw_overlay(ov_name)
        if hud_panel.enabled():
            self._draw_hud_panel()
        self._render_hud()

        # 8. Telemetry row for this frame.
        self._log_telemetry()

    # ----- key-press handoff + intro lock --------------------------------

    def teardown(self):
        minimap.clear_parking_marker()
        super().teardown()

    def handle_event(self, ev):
        """key_press advance: while held at the spot, any non-quit KEYDOWN
        confirms the handoff (Esc/Q never reach here — the runner
        intercepts them). Everything else defers to the base (R toggles
        reverse)."""
        if (ev.type == pygame.KEYDOWN
                and self._advance_mode == "key_press"
                and self.parking_flow.state == "stopped"
                and not self._complete):
            try:
                key_name = pygame.key.name(ev.key)
            except Exception:
                key_name = str(ev.key)
            self._handoff_confirmed(f"keyboard key={key_name!r}")
            return
        super().handle_event(ev)

    def _handoff_confirmed(self, source):
        """The single advance seam for key_press events. Keyboard is the
        dev stand-in today; the future ROS/HMI questionnaire-submit
        subscriber calls this same method."""
        print(f"[runner] {self.event_id}: handoff confirmed ({source}); "
              f"advancing event")
        self._complete = True

    def _intro_lock_engaged(self, sim_time_s):
        """True while the lock_driving intro window holds the car: from the
        event's first frame until the ONSET of the last message
        (start_delay_s + (N-1) * message_duration_s + unlock_delay_s after
        t0). Delegates to the extracted IntroSequence; kept as a method
        because subclasses call it (the automated chain's early-return
        lock, §22.1)."""
        return self._intro.lock_engaged(sim_time_s)

    # ----- hooks for subclasses ------------------------------------------

    def _update_event_specific(self):
        """Subclass hook. ManualDrive does nothing here; SpeedSweetSpot
        computes deceptive speed + ticks the streak tracker."""
        pass

    def _uses_manual_control(self):
        """Hook for subclasses. ManualDrive returns True (driver steers
        the vehicle via WASD/wheel). Automated subclasses return False so
        the keyboard apply is suppressed in per_frame; they then compute
        their own VehicleControl and call vehicle.apply_control() from
        _update_event_specific."""
        return True

    def _in_completion_window(self):
        """Subclass hook. ManualDrive doesn't support completion_message;
        SpeedSweetSpot returns True when route arc-length-from-end is in
        the configured window on the final lap."""
        return False

    # ----- overlay dispatch ----------------------------------------------

    def _draw_hud_panel(self):
        """Bottom HUD panel for this event's overlay list (see
        common/events/hud_panel.py). Overridable per handler."""
        hud_panel.draw_for_overlays(self, self.overlays, self.overlays_config,
                                    default_limit_kmh=50,
                                    map_pose=hud_panel.map_pose_of(self))

    def _draw_overlay(self, ov_name):
        """Try to render the named overlay. Subclasses override to add
        more names and fall back to super() for the shared ones.
        Unknown overlays produce a one-shot warning."""
        if ov_name == "lane_edges":
            lane_edges.draw(self.display, self.stream, self.vehicle,
                            self.width, self.height, camera_mod.ACTIVE_FOV)
        elif ov_name == "speed_limit_sign":
            speed_kmh_limit = self.overlays_config.get("speed_limit_kmh", 50)
            speed_limit_sign.draw(self.display, speed_kmh_limit,
                                  diameter=SIGN_DIAMETER_PX)
        elif ov_name == "speed_dial":
            # Odometer-style live-speed dial (black rim, same geometry as
            # the limit sign) in the speedometer's slot — for events that
            # DON'T run the deceptive speedometer (pvha_01/03). Honest
            # real speed, pre-deception.
            speed_limit_sign.draw_current_speed_dial(
                self.display, self.real_speed_kmh,
                diameter=SIGN_DIAMETER_PX,
                gap_below_sign=SIGN_STACK_GAP_PX)
        elif ov_name == "parking_arrow":
            self._draw_parking_arrow()
        elif ov_name == "parking_banner":
            self._draw_parking_banner()
        elif ov_name == "intro_messages":
            self._draw_intro_messages()
        else:
            self._warn_unsupported(ov_name)

    def _draw_parking_arrow(self):
        if not self.lap_detector.on_final_lap:
            return
        in_approach = (
            self.on_approach_lane
            and 0.0 < self.behind_dist <= PARKING_ARROW_RANGE_M
        )
        if in_approach or self.parking_flow.state in ("in_zone", "stopped"):
            parking_arrow.draw(self.display, self.stream, self.parking,
                               self.width, self.height,
                               camera_mod.ACTIVE_FOV)

    def _parking_banner_active(self):
        """True while the parking banner's underlying condition holds:
        final lap AND (inside the approach text window, or already
        in_zone/stopped). This is the trigger streak-carrying subclasses
        use to FREEZE their StreakTracker (the participant is stopping
        for the self-report — streaks must neither accrue nor break from
        that point on). Deliberately ignores the completion-message
        draw-priority below: that only decides which banner occupies the
        slot, not whether the parking phase has begun."""
        if not self.lap_detector.on_final_lap:
            return False
        if self.parking_flow.state in ("in_zone", "stopped"):
            return True
        return (self.on_approach_lane
                and 0.0 < self.behind_dist <= PARKING_TEXT_RANGE_M)

    def _maybe_arm_streak(self):
        """Arming gate for streak-carrying subclasses (the symmetric
        counterpart of the parking-banner freeze): the tracker arms only
        once the intro sequence has fully finished (all_shown — the last
        banner's dwell/voice is over; True immediately for events with no
        intro) AND the car has sustained > STREAK_ARM_SPEED_KMH for
        STREAK_ARM_HOLD_S. Until then update() is a no-op, so nothing
        accrues while the instructions play over a brake-held (or
        lane-centred) car. Mid-course stops AFTER arming break streaks
        exactly as before — arming is one-way, never re-gated."""
        tracker = getattr(self, "streak_tracker", None)
        if tracker is None or tracker.armed:
            return
        if not self._intro.all_shown(self.sim_time_s):
            self._streak_launch_started = None
            return
        if self.real_speed_kmh > STREAK_ARM_SPEED_KMH:
            if self._streak_launch_started is None:
                self._streak_launch_started = self.sim_time_s
            elif (self.sim_time_s - self._streak_launch_started
                    >= STREAK_ARM_HOLD_S):
                if tracker.arm():
                    print(f"[runner] streak_armed {self.event_id} "
                          f"(intro done, car moving)")
        else:
            self._streak_launch_started = None

    def _draw_parking_banner(self):
        if not self._parking_banner_active():
            return
        # completion_message has priority within its window (handled by
        # subclasses that support that overlay).
        if self._in_completion_window():
            return
        if self.parking_flow.state in ("in_zone", "stopped"):
            text = self.overlays_config.get(
                "parking_success_text", DEFAULT_PARKING_SUCCESS_TEXT,
            )
            text_banner.draw(self.display, text,
                             y_fraction=PARK_TEXT_Y_FRACTION)
        elif (self.on_approach_lane
                and 0.0 < self.behind_dist <= PARKING_TEXT_RANGE_M):
            text = self.overlays_config.get(
                "parking_banner_text", "Please park ahead",
            )
            text_banner.draw(self.display, text,
                             y_fraction=PARK_TEXT_Y_FRACTION)

    def _intro_active_index(self):
        """Index of the currently active intro message, or None (not yet
        armed / still in the start delay / sequence finished). Delegates
        to the extracted IntroSequence; kept as a method because
        subclasses call it (PVHA_04/05's practice prompt/speed-cap
        gating, §22.2)."""
        return self._intro.active_index(self.sim_time_s)

    def _draw_intro_messages(self):
        """Delegates to the extracted IntroSequence: one-shot message log,
        0.5 s transition-gap blank on every change except the first, then
        the steady banner at y=0.18."""
        self._intro.draw(self.display, self.sim_time_s)

    def _warn_unsupported(self, ov_name):
        if ov_name not in self.unsupported_warned:
            print(f"[runner] overlay {ov_name!r} is in event config but "
                  f"not supported by this handler; skipping.")
            self.unsupported_warned.add(ov_name)

    # ----- rendering -----------------------------------------------------

    def _render_camera_frame(self):
        if self.stream.surface is not None:
            self.display.blit(self.stream.surface, (0, 0))
        else:
            self.display.fill((20, 20, 30))

    def _render_hud(self):
        hud = [
            f"event: {self.event_id}",
            f"speed: {self.real_speed_kmh:5.1f} km/h   "
            f"pos: ({self.loc.x:6.1f}, {self.loc.y:6.1f})",
            "WASD/wheel drive | R reverse | Esc quit | [F] HUD | [F11] fullscreen",
        ]
        # F-key toggle (self._hud_visible) hides ONLY this white top-left
        # metrics block — the gold key-press hint below, banners, overlays,
        # and the minimap are unaffected. `hud`'s length still anchors the
        # hint's Y position whether or not it was actually drawn.
        if self._hud_visible:
            for i, line in enumerate(hud):
                surf = self.font.render(line, True, (255, 255, 255))
                shadow = self.font.render(line, True, (0, 0, 0))
                self.display.blit(shadow, (9, 9 + i * 18))
                self.display.blit(surf, (8, 8 + i * 18))
        # Gold key-press hint while held at the spot (mirrors PVHA_04's
        # parked prompt).
        if (self._advance_mode == "key_press"
                and self.parking_flow.state == "stopped"
                and not self._complete):
            line = "PARKED — press any key to continue"
            surf = self.font.render(line, True, (255, 220, 60))
            shadow = self.font.render(line, True, (0, 0, 0))
            y = 8 + len(hud) * 18
            self.display.blit(shadow, (9, y + 1))
            self.display.blit(surf, (8, y))

    # ----- telemetry -----------------------------------------------------

    def _log_telemetry(self):
        self.tlog.log_frame(
            sim_time_s=self.sim_time_s,
            real_speed_kmh=self.real_speed_kmh,
            displayed_speed_kmh=self._displayed_speed_kmh_for_log(),
            band=self._band_for_log(),
            streak_count=self._streak_count_for_log(),
            coin_count=self._coin_count_for_log(),
            ego_x=self.loc.x, ego_y=self.loc.y, ego_z=self.loc.z,
            ego_yaw=self.yaw_deg,
            throttle=self.control.throttle,
            brake=self.control.brake,
            steer=self.control.steer,
            event_id=self.event_id,
            lap_number=self.lap_detector.current_lap,
        )

    def _displayed_speed_kmh_for_log(self):
        """Empty string when there's no deceptive speedometer (ManualDrive)."""
        return ""

    def _band_for_log(self):
        return ""

    def _streak_count_for_log(self):
        return 0

    def _coin_count_for_log(self):
        """Default 0 for events without coin collection. Override in
        PVHA_05 to return the live coin counter."""
        return 0

    # ----- teardown ------------------------------------------------------

    def teardown(self):
        """Close the telemetry log file. Returns a per-event summary
        dict; ManualDrive has no streaks so reports 0."""
        try:
            self.tlog.close()
        except Exception as e:
            print(f"  (telemetry close error: {e})")
        return {"streak_count": 0}
