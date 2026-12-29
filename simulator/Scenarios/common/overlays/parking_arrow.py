"""
parking_arrow.py — Floating, blinking AR arrow above the parking spot.

Replaces the earlier ground outline. The arrow is suspended in mid-air a few
metres above the parking pose, billboarded so it always faces the camera
horizontally (so it never appears edge-on), and fades on/off with a sinusoidal
alpha so it reads as a blinking "park here" indicator.

Map-agnostic — caller passes the parking pose dict (typically from a
quadrant's route.json). No trigger / range logic here; the overlay just
renders. Whether to call it on a given frame is the runner's decision.
"""

import math
import time

import numpy as np
import pygame


NEON_GREEN = (57, 255, 20)

# Arrow geometry, in metres, defined in the billboard plane:
ARROW_HEIGHT_M = 2.0          # tip-to-base vertical extent
ARROW_HALF_WIDTH_M = 0.7      # half of the arrow's base width
ARROW_FLOAT_HEIGHT_M = 3.5    # height above the road surface

# Blink: alpha follows a sine wave with this period; outline pulses between
# MIN_ALPHA and MAX_ALPHA, fill is 35% of the outline so the interior stays
# subtle while the edge does the attention-grabbing.
BLINK_PERIOD_S = 1.2
BLINK_MIN_ALPHA = 70
BLINK_MAX_ALPHA = 230
FILL_ALPHA_SCALE = 0.35

OUTLINE_WIDTH_PX = 2
MIN_FORWARD_M = 0.05

_alpha_surf = None
_alpha_size = (0, 0)


def _alpha_surface(width, height):
    global _alpha_surf, _alpha_size
    if _alpha_surf is None or _alpha_size != (width, height):
        _alpha_surf = pygame.Surface((width, height), pygame.SRCALPHA)
        _alpha_size = (width, height)
    _alpha_surf.fill((0, 0, 0, 0))
    return _alpha_surf


def _billboard_corners(parking, camera_world_location):
    """Three world-coord corners of a downward-pointing triangle that faces
    the camera horizontally. The triangle's base is at the top, its tip
    points down toward the parking pose on the road."""
    cx = parking["x"]
    cy = parking["y"]
    cz_center = parking["z"] + ARROW_FLOAT_HEIGHT_M

    # Horizontal vector from arrow center toward camera (ignore z so the arrow
    # stays upright regardless of camera pitch).
    dx = camera_world_location.x - cx
    dy = camera_world_location.y - cy
    nrm = math.hypot(dx, dy)
    if nrm < 1e-3:
        # Camera directly above the arrow — fall back to an arbitrary heading.
        ux, uy = 1.0, 0.0
    else:
        ux, uy = dx / nrm, dy / nrm

    # "Right" in the billboard plane, in the XY world plane:
    rx, ry = -uy, ux

    half_h = ARROW_HEIGHT_M / 2.0
    top_left = (
        cx - ARROW_HALF_WIDTH_M * rx,
        cy - ARROW_HALF_WIDTH_M * ry,
        cz_center + half_h,
    )
    top_right = (
        cx + ARROW_HALF_WIDTH_M * rx,
        cy + ARROW_HALF_WIDTH_M * ry,
        cz_center + half_h,
    )
    tip = (cx, cy, cz_center - half_h)
    return [top_left, top_right, tip]


def _project(world_pt, inv_matrix, fx, fy, cx_img, cy_img):
    cam = inv_matrix @ np.array([world_pt[0], world_pt[1], world_pt[2], 1.0])
    forward = cam[0]
    if forward <= MIN_FORWARD_M:
        return None
    u = fx * (cam[1] / forward) + cx_img
    v = fy * (-cam[2] / forward) + cy_img
    return (int(round(u)), int(round(v)))


def draw(display, stream, parking, width, height, fov_deg):
    """Draw the blinking AR parking arrow. No-op if there is no camera frame
    yet or the arrow is behind the camera."""
    if stream.last_transform is None:
        return

    fx = width / (2 * math.tan(math.radians(fov_deg / 2)))
    fy = fx
    cx_img, cy_img = width / 2, height / 2
    inv = np.array(stream.last_transform.get_inverse_matrix())

    corners = _billboard_corners(parking, stream.last_transform.location)
    pts = [_project(c, inv, fx, fy, cx_img, cy_img) for c in corners]
    if any(p is None for p in pts):
        return

    phase = time.monotonic() * (2 * math.pi / BLINK_PERIOD_S)
    blend = 0.5 + 0.5 * math.sin(phase)
    alpha_outline = int(BLINK_MIN_ALPHA + (BLINK_MAX_ALPHA - BLINK_MIN_ALPHA) * blend)
    alpha_fill = int(alpha_outline * FILL_ALPHA_SCALE)

    overlay = _alpha_surface(width, height)
    pygame.draw.polygon(overlay, NEON_GREEN + (alpha_fill,), pts)
    pygame.draw.polygon(overlay, NEON_GREEN + (alpha_outline,), pts, OUTLINE_WIDTH_PX)
    display.blit(overlay, (0, 0))
