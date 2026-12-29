"""
speedometer.py — Round speedometer sign showing the deceptive displayed speed.

HUD overlay (not AR). Visually mirrors speed_limit_sign.py's circular shape
so the two read as a matched pair stacked top-right, but distinguished by:
  - thicker outer ring,
  - the ring is COLOUR-CODED by deception band (green / yellow / red),
  - in the red band, only the OUTLINE blinks — the white face and the black
    numeral stay continuously visible so the participant can always read
    their displayed speed while the colour cue pulses.

Caller computes (displayed_speed_kmh, band) via
common.speed_deception.compute_display and passes them in here. This module
has no idea about real speed.
"""

import pygame
import pygame.gfxdraw


BAND_COLOURS = {
    "green":  (40, 180, 70),
    "yellow": (230, 200, 40),
    "red":    (210, 40, 40),
}
SIGN_WHITE = (255, 255, 255)
NUMERAL_BLACK = (0, 0, 0)

# PVHA side-icon column at 2x (owner request 2026-08-17). This module is
# PVHA-only, so its constants double directly; sizes are absolute px
# (NEVER width fractions — the recording screen is 32:9).
DEFAULT_DIAMETER = 180
DEFAULT_MARGIN_PX = 20
# Stacked below the speed_limit_sign — PVHA draws that sign at 180 px
# (ManualDriveHandler passes it explicitly). Gap of 20 px between them.
SPEED_LIMIT_DIAMETER = 180
GAP_BELOW_SPEED_LIMIT_PX = 20

RIM_FRACTION = 0.18              # thicker rim than speed_limit_sign
NUMERAL_HEIGHT_FRACTION = 0.50

BLINK_HZ = 1.0                   # red-band blink rate (one toggle per 0.5s)

_font_cache = {}


def _font_for(size):
    if size not in _font_cache:
        _font_cache[size] = pygame.font.SysFont("arial", size, bold=True)
    return _font_cache[size]


def _aa_filled_circle(surf, color, center, radius):
    pygame.gfxdraw.filled_circle(surf, center[0], center[1], radius, color)
    pygame.gfxdraw.aacircle(surf, center[0], center[1], radius, color)


def draw(display, displayed_speed_kmh, band, sim_time_s,
         diameter=DEFAULT_DIAMETER, margin=DEFAULT_MARGIN_PX):
    """Draw the speedometer below the speed_limit_sign in the top-right.

    `band` must be one of "green" / "yellow" / "red". For red, the rim
    colour blinks (red on, white off — i.e. the rim "disappears" against
    the white face) at BLINK_HZ; the white face and the black numeral
    stay solid throughout. For green and yellow the rim is solid."""
    rim_color = BAND_COLOURS.get(band, BAND_COLOURS["green"])
    # In the red band, alternate the rim colour with the face colour on
    # half-cycles of BLINK_HZ. The face + numeral keep drawing normally,
    # so the displayed speed is always readable while the red outline
    # pulses on and off.
    if band == "red" and int(sim_time_s * 2.0 * BLINK_HZ) % 2 == 1:
        rim_color = SIGN_WHITE

    w = display.get_width()
    radius = diameter // 2
    cx = w - margin - radius
    cy = margin + SPEED_LIMIT_DIAMETER + GAP_BELOW_SPEED_LIMIT_PX + radius
    rim = max(2, int(diameter * RIM_FRACTION))

    _aa_filled_circle(display, rim_color, (cx, cy), radius)
    _aa_filled_circle(display, SIGN_WHITE, (cx, cy), radius - rim)

    font_size = int(diameter * NUMERAL_HEIGHT_FRACTION)
    text = _font_for(font_size).render(
        str(int(round(displayed_speed_kmh))), True, NUMERAL_BLACK
    )
    display.blit(text, text.get_rect(center=(cx, cy)))
