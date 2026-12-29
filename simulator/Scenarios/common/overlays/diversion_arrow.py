"""
diversion_arrow.py — big red LEFT-pointing AR arrow on the diversion board.

NVHA_01's sanctioned-diversion cue (static.prop.trafficwarning) needs a
directional arrow on its board; a CARLA prop's texture cannot be edited at
runtime, so the arrow is an AR overlay: a solid red left-pointing arrow
billboarded at the board's world position and projected onto the driver
camera (same projection as parking_arrow.py — caller passes
camera_mod.ACTIVE_FOV, per the root CLAUDE.md AR rule). Billboarding makes
the arrow face the camera regardless of the prop mesh's orientation, and
"left" is the VIEWER's left, which is what a diversion arrow means to the
approaching driver.

Caller passes `board` = {x, y, z, width_m, height_m}: z is the arrow's
CENTRE height in world coords (the board face centre), width_m spans the
board face. Range gating is the caller's job; this module only no-ops when
the board is behind the camera or there is no frame yet.
"""

import math

import numpy as np
import pygame


ARROW_RED = (215, 25, 25)
OUTLINE_WHITE = (245, 245, 245)     # thin rim so the red pops on the board
FILL_ALPHA = 235
OUTLINE_ALPHA = 255
OUTLINE_WIDTH_PX = 2
MIN_FORWARD_M = 0.05

# Arrow shape fractions (of width_m / height_m): head takes the left 40%,
# the shaft the rest at half the head's height.
HEAD_LEN_FRAC = 0.40
SHAFT_HALF_FRAC = 0.25              # shaft half-height, of height_m

_alpha_surf = None
_alpha_size = (0, 0)


def _alpha_surface(width, height):
    global _alpha_surf, _alpha_size
    if _alpha_surf is None or _alpha_size != (width, height):
        _alpha_surf = pygame.Surface((width, height), pygame.SRCALPHA)
        _alpha_size = (width, height)
    _alpha_surf.fill((0, 0, 0, 0))
    return _alpha_surf


def _arrow_corners(board, camera_world_location):
    """World-coord corners of a LEFT-pointing arrow on a vertical plane
    billboarded toward the camera (upright regardless of camera pitch).
    Left = the viewer's left."""
    bx, by, bz = board["x"], board["y"], board["z"]
    w = float(board.get("width_m", 2.0))
    h = float(board.get("height_m", 0.9))

    # Horizontal view direction camera -> board.
    vx = bx - camera_world_location.x
    vy = by - camera_world_location.y
    nrm = math.hypot(vx, vy)
    if nrm < 1e-3:
        vx, vy = 1.0, 0.0
    else:
        vx, vy = vx / nrm, vy / nrm
    # Viewer's LEFT in world XY (CARLA left-handed: screen-right = view
    # direction rotated to (-vy, vx), so left is its negation).
    lx, ly = vy, -vx

    half_w = w / 2.0
    head_x = -half_w + w * HEAD_LEN_FRAC      # head/shaft boundary (u axis)
    half_h = h / 2.0
    shaft_half = h * SHAFT_HALF_FRAC

    # (u, v) in the billboard plane: u along viewer-left NEGATED (so +u =
    # viewer-right), v up. Tip sits at u = -half_w (far viewer-left).
    shape_uv = [
        (-half_w, 0.0),               # tip
        (head_x, +half_h),            # head top
        (head_x, +shaft_half),        # shaft top-left
        (+half_w, +shaft_half),       # shaft top-right
        (+half_w, -shaft_half),       # shaft bottom-right
        (head_x, -shaft_half),        # shaft bottom-left
        (head_x, -half_h),            # head bottom
    ]
    # +u = viewer-right = -(lx, ly).
    return [(bx - u * lx, by - u * ly, bz + v) for (u, v) in shape_uv]


def _project(world_pt, inv_matrix, fx, fy, cx_img, cy_img):
    cam = inv_matrix @ np.array([world_pt[0], world_pt[1], world_pt[2], 1.0])
    forward = cam[0]
    if forward <= MIN_FORWARD_M:
        return None
    u = fx * (cam[1] / forward) + cx_img
    v = fy * (-cam[2] / forward) + cy_img
    return (int(round(u)), int(round(v)))


def draw(display, stream, board, width, height, fov_deg):
    """Draw the red left arrow on the board. No-op without a camera frame
    or with any corner behind the camera."""
    if stream.last_transform is None:
        return
    fx = width / (2 * math.tan(math.radians(fov_deg / 2)))
    fy = fx
    cx_img, cy_img = width / 2, height / 2
    inv = np.array(stream.last_transform.get_inverse_matrix())

    corners = _arrow_corners(board, stream.last_transform.location)
    pts = [_project(c, inv, fx, fy, cx_img, cy_img) for c in corners]
    if any(p is None for p in pts):
        return

    overlay = _alpha_surface(width, height)
    pygame.draw.polygon(overlay, ARROW_RED + (FILL_ALPHA,), pts)
    pygame.draw.polygon(overlay, OUTLINE_WHITE + (OUTLINE_ALPHA,), pts,
                        OUTLINE_WIDTH_PX)
    display.blit(overlay, (0, 0))
