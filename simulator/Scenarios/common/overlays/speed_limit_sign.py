"""
speed_limit_sign.py — Draw a German-style round speed-limit sign in screen space.

HUD overlay (not AR). Renders a circular red-ringed sign with a black numeral in
the centre, anchored to the top-right corner of the pygame display. Map-agnostic;
caller passes the integer speed value to display.

This is a static signpost — it shows the configured limit, not the ego's
current speed. `draw_current_speed_dial` below reuses the exact same
circle geometry for a LIVE odometer-style dial (black rim, current speed)
on events that don't run the deceptive speedometer.

DEFAULT_DIAMETER stays 90: PVLA and BASELINE draw the sign at this size.
PVHA renders its whole side-icon column at 2x (owner request 2026-08-17)
by passing diameter/gap explicitly from ManualDriveHandler.
"""

import pygame
import pygame.gfxdraw


# Approximations of German "Verkehrsrot" (traffic red) and standard sign white.
RIM_RED = (200, 30, 30)
RIM_BLACK = (0, 0, 0)
SIGN_WHITE = (255, 255, 255)
NUMERAL_BLACK = (0, 0, 0)

DEFAULT_DIAMETER = 90
DEFAULT_MARGIN_PX = 20
RIM_FRACTION = 0.12                # rim thickness as a fraction of diameter
NUMERAL_HEIGHT_FRACTION = 0.55     # numeral pixel height as a fraction of diameter

_font_cache = {}


def _font_for(size):
    if size not in _font_cache:
        # Bold sans-serif approximates DIN 1451 closely enough for the HUD.
        _font_cache[size] = pygame.font.SysFont("arial", size, bold=True)
    return _font_cache[size]


def _aa_filled_circle(surf, color, center, radius):
    """Filled circle with an anti-aliased outline so the rim looks clean."""
    pygame.gfxdraw.filled_circle(surf, center[0], center[1], radius, color)
    pygame.gfxdraw.aacircle(surf, center[0], center[1], radius, color)


def draw(display, speed_kmh, diameter=DEFAULT_DIAMETER, margin=DEFAULT_MARGIN_PX,
         margin_x=None, margin_y=None):
    """Draw a German-style round speed-limit sign in the top-right corner.

    margin_x / margin_y override `margin` per-axis (each falls back to
    `margin` when None) — lets callers shift the sign clear of other
    top-right widgets (e.g. BASELINE's minimap) without moving the
    historical default position for existing callers.
    """
    w = display.get_width()
    radius = diameter // 2
    cx = w - (margin if margin_x is None else margin_x) - radius
    cy = (margin if margin_y is None else margin_y) + radius
    rim = max(2, int(diameter * RIM_FRACTION))

    _aa_filled_circle(display, RIM_RED, (cx, cy), radius)
    _aa_filled_circle(display, SIGN_WHITE, (cx, cy), radius - rim)

    font_size = int(diameter * NUMERAL_HEIGHT_FRACTION)
    text = _font_for(font_size).render(str(int(speed_kmh)), True, NUMERAL_BLACK)
    display.blit(text, text.get_rect(center=(cx, cy)))


def draw_current_speed_dial(display, speed_kmh, diameter=DEFAULT_DIAMETER,
                            margin=DEFAULT_MARGIN_PX, gap_below_sign=10,
                            margin_x=None, margin_y=None):
    """Odometer-style CURRENT-speed dial: same circle geometry and rim
    thickness as the limit sign, but the rim is BLACK and the centred
    integer is the live speed in km/h. Stacked directly below the limit
    sign (the slot the deceptive speedometer occupies on sweet-spot
    events), so non-sweet-spot events show the same top-right column.

    margin_x / margin_y override `margin` per-axis (each falls back to
    `margin` when None) — same escape hatch as `draw()`, so callers can
    keep the dial column-aligned with a sign shifted clear of other
    top-right widgets, or (passing a negative gap_below_sign) place the
    dial directly in the sign's slot when no sign is drawn at all."""
    w = display.get_width()
    radius = diameter // 2
    cx = w - (margin if margin_x is None else margin_x) - radius
    cy = (margin if margin_y is None else margin_y) + diameter + gap_below_sign + radius
    rim = max(2, int(diameter * RIM_FRACTION))

    _aa_filled_circle(display, RIM_BLACK, (cx, cy), radius)
    _aa_filled_circle(display, SIGN_WHITE, (cx, cy), radius - rim)

    font_size = int(diameter * NUMERAL_HEIGHT_FRACTION)
    text = _font_for(font_size).render(
        str(int(round(speed_kmh))), True, NUMERAL_BLACK)
    display.blit(text, text.get_rect(center=(cx, cy)))
