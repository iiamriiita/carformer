"""
speed_governor.py — proportional manual-throttle speed governor.

Extracted VERBATIM from common/events/nvla/nvla_drive.py (2026-08-17) so
NVHA can reuse it without a cross-quadrant import; nvla_drive re-exports
both names, so every existing import path (handlers, the offline test
Test/nav_line_and_governor_test.py) keeps working. Pure logic — no carla,
no pygame.
"""

# Width of the throttle taper band below the speed cap, in km/h. Inside the
# band the throttle CEILING falls linearly from 1.0 (at cap - band) to 0.0 (at
# the cap), which is what stops the governor from oscillating — see
# _govern_speed.
#
# The band has to be wider than the driveline dead time can swing the speed,
# or the limit cycle comes back. Swept against a first-order plant with a pure
# transport delay standing in for CARLA's gearbox shift lag (the delay is what
# makes the old on/off version cycle at all):
#
#   band |  settles  | stable up to dead time of
#   -----+-----------+---------------------------
#    2.0 |  99.4     |  0.15 s   (breaches the cap past that)
#    4.0 |  98.8     |  0.30 s
#    6.0 |  98.3     |  0.50 s
#    8.0 |  97.7     |  0.75 s   <- chosen: covers realistic shift lag
#
# Narrower holds nearer the cap but stiffens the loop; wider settles further
# below it. Because the car settles where the ceiling equals the throttle the
# speed needs, the hold sits a little UNDER the cap (~97.7 for a 100 cap on the
# Seat Leon). If a true ~100 km/h cruise is wanted, raise max_speed_kmh to
# ~103 rather than narrowing the band.
GOVERNOR_TAPER_KMH = 8.0


def _govern_speed(control, speed_kmh, cap_kmh, taper_kmh=GOVERNOR_TAPER_KMH):
    """Hold the car at or below cap_kmh by tapering the throttle CEILING.

    A GOVERNOR, not a brake: it only ever lowers throttle, never adds brake and
    never touches steer, so it feels like the engine running out of pull
    rather than the car fighting the driver. It also cannot interfere with a
    deliberate brake hold (parking cue, intro lock) for the same reason.

    PROPORTIONAL, not on/off. The original version zeroed throttle outright at
    the cap, which is a bang-bang loop: throttle 1.0 -> over the cap -> 0.0 ->
    engine-brakes back under -> 1.0 again. Held at full pedal that limit-cycled
    the speed between ~95 and 100 km/h, and because engine_audio's rev is
    mostly throttle-driven (REV_MODE="throttle", THR_MODE_THROTTLE_W=0.65,
    with the speed term already saturated above 70 km/h) the same square wave
    came straight out of the speakers as a surging engine note.

    Tapering the ceiling over the last `taper_kmh` gives the loop a stable
    equilibrium instead: the car settles where the ceiling equals the throttle
    that particular speed actually needs, and simply sits there. Speed and
    throttle both go steady, so the audio does too. The cap is still a hard
    ceiling — at or above it the ceiling is 0.0.

    Call it LAST in per_frame. The runner merges wheel input BEFORE
    per_frame (run_segment.py:422) and sends the control AFTER
    (run_segment.py:435), so a clamp at the end of per_frame catches the
    pedal and the keyboard both. It does nothing under TM autopilot, where
    the runner never sends this control at all — see the note on
    max_speed_kmh in the NVLA event YAMLs.
    """
    if cap_kmh <= 0.0 or control.throttle <= 0.0:
        return
    band = max(1e-6, float(taper_kmh))
    ceiling = (cap_kmh - speed_kmh) / band
    if ceiling >= 1.0:
        return                      # outside the band — driver has full pedal
    control.throttle = min(control.throttle, max(0.0, ceiling))
