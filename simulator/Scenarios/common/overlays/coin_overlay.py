"""
coin_overlay.py — Floating shiny-gold AR coins above the road.

Renders coins as billboarded gold discs hovering ~1m above the
ground at each coin position from coins.json. The vehicle drives
straight through them -- this is a pure pygame overlay, no CARLA
physics involvement.

Pattern-matches parking_arrow.py:
  - reads camera transform from stream.last_transform,
  - projects world-space coin positions to screen pixels,
  - draws a per-frame-scaled sprite per visible coin.

Visual style: shiny gold metallic disc with a baked-in Euro glyph.
The sprite is built once at module load (radial gradient + glyph),
then animated each frame by horizontal-scaling to mimic
Subway-Surfers-style spinning around the vertical axis. All coins
rotate in phase at ROTATION_HZ so the field of coins breathes
together rather than each animating independently.

Range gating: a coin is only rendered if its world position is
within COIN_VISIBILITY_RANGE_M of the ego. This matches the
roadblock visibility window so coins and roadblocks fade in/out
at the same distance, and keeps far-away coins (e.g. on the
opposite side of the loop when the ego happens to face them) from
appearing as distracting screen-edge dots.
"""

import math
import time

import numpy as np
import pygame


# Coin world geometry.
COIN_FLOAT_HEIGHT_M = 1.0      # height above the coin's stored z

# Visibility window. Matches ROADBLOCK_SPAWN_AHEAD_M from
# speed_sweet_spot_automated.py so coins and roadblocks share
# the same fade-in distance.
COIN_VISIBILITY_RANGE_M = 50.0

# Apparent radius in metres -- the disc is billboarded but its
# rendered pixel size is determined by perspective division at
# render time. 0.6 m corresponds to a coin you'd notice clearly
# at 30 m and still see at 50 m. Visible-but-not-overwhelming.
COIN_RADIUS_M = 0.6

# Sprite resolution. Pre-rendered once at module load. 128 px is
# more than enough at typical viewing distances (the perspective
# projection downsamples it to ~20-60 px on screen anyway).
SPRITE_SIZE_PX = 128

# Rotation animation. The coin face is foreshortened by a sinusoidal
# scale_x factor to mimic Subway-Surfers-style vertical-axis spinning.
# One full rotation per second; all coins rotate in phase so the
# field of coins "breathes" together rather than each coin animating
# independently (which would read as chaotic).
ROTATION_HZ = 1.0

# Fixed translucent alpha (no more pulse). Translucent enough that
# roadblocks behind a coin remain visible; opaque enough that the
# gold gradient + € glyph still read clearly.
COIN_ALPHA = 200

# When the coin's foreshortening factor falls below this, don't render
# at all. Avoids drawing 1-px-wide degenerate sprites during the brief
# moment when the coin is edge-on. Visually identical to "coin invisible
# for one frame in the middle of the rotation."
ROTATION_MIN_VISIBLE_SCALE = 0.05

# Base gradient colors -- baked into the sprite, then tinted.
# Brighter / more neon than before so the translucent disc still
# reads as gold against varied backgrounds.
GOLD_CORE = (255, 250, 180)               # bright pale gold at the highlight
GOLD_EDGE = (220, 170, 30)                # lighter gold at the rim
HIGHLIGHT_OFFSET_PX = 18                  # how far the highlight sits from center
                                          # (upper-left direction)

# Euro glyph in the center. Renders ABOVE the gradient (more opaque
# than the disc itself) so the symbol stays readable even when the
# disc is mostly see-through. Subtle highlight color so it reads as
# embossed rather than stamped flat.
EURO_GLYPH = "€"           # €
EURO_GLYPH_FONT_FAMILY = "arial"
EURO_GLYPH_COLOR = (60, 40, 0)   # dark brown -- like an engraving
EURO_GLYPH_ALPHA = 220           # opaque enough to read at small sizes
EURO_GLYPH_SCALE = 0.55          # fraction of sprite size the glyph occupies

# Alpha fade-out at the disc edge so the coin reads as a glowing
# disc rather than a circle. Replaces the previous dark outline ring.
EDGE_FADE_PX = 8

MIN_FORWARD_M = 0.05
MAX_FORWARD_M = 60.0                      # don't render coins beyond this even
                                          # if range gate is wider; keeps the
                                          # near plane consistent with the
                                          # recorder's existing constants.


def _build_gold_sprite():
    """Pre-render the radial-gradient coin sprite once. Returns a
    pygame.Surface with per-pixel alpha. Called at module load and
    cached in _SPRITE; never re-rendered.

    Stages:
      1. Per-pixel gradient + soft alpha fade-out at the rim.
      2. Bake a Euro glyph centered on the disc, slightly more
         opaque than the disc itself so it reads as engraved.
    """
    # Defensive: the SysFont call below needs pygame.font initialised.
    # pygame.init() is idempotent and so is font.init() -- safe to call
    # here so the sprite can build even if the caller hasn't.
    pygame.font.init()

    size = SPRITE_SIZE_PX
    surf = pygame.Surface((size, size), pygame.SRCALPHA)
    center = size / 2.0
    # Highlight position: upper-left of center.
    hx = center - HIGHLIGHT_OFFSET_PX
    hy = center - HIGHLIGHT_OFFSET_PX
    coin_radius_px = size / 2.0 - 4   # small margin from sprite edge

    for y in range(size):
        for x in range(size):
            # Distance to disc center; outside the disc -> transparent.
            d_center = math.hypot(x - center, y - center)
            if d_center > coin_radius_px:
                continue
            # Soft alpha fade-out at the disc edge so the coin blends
            # into the camera frame instead of having a hard rim.
            edge_factor = 1.0
            if d_center > coin_radius_px - EDGE_FADE_PX:
                edge_factor = (coin_radius_px - d_center) / EDGE_FADE_PX
                edge_factor = max(0.0, min(1.0, edge_factor))
            # Inside the disc: gradient from GOLD_CORE near the
            # highlight to GOLD_EDGE near the rim.
            d_hl = math.hypot(x - hx, y - hy)
            t = d_hl / (coin_radius_px * 1.3)   # 1.3 stretches the gradient
                                                # so edges still have some core
                                                # contribution -- looks softer
            t = max(0.0, min(1.0, t))
            r = int(GOLD_CORE[0] + t * (GOLD_EDGE[0] - GOLD_CORE[0]))
            g = int(GOLD_CORE[1] + t * (GOLD_EDGE[1] - GOLD_CORE[1]))
            b = int(GOLD_CORE[2] + t * (GOLD_EDGE[2] - GOLD_CORE[2]))
            a = int(255 * edge_factor)
            surf.set_at((x, y), (r, g, b, a))

    # Bake the Euro symbol into the sprite. Rendered at high resolution
    # into the sprite once; smoothscale later projects it down to per-
    # coin pixel size at draw time.
    try:
        glyph_font = pygame.font.SysFont(
            EURO_GLYPH_FONT_FAMILY,
            int(SPRITE_SIZE_PX * EURO_GLYPH_SCALE),
            bold=True,
        )
        glyph_surf = glyph_font.render(
            EURO_GLYPH, True, EURO_GLYPH_COLOR,
        )
        glyph_surf.set_alpha(EURO_GLYPH_ALPHA)
        glyph_rect = glyph_surf.get_rect()
        glyph_rect.center = (int(size / 2), int(size / 2))
        surf.blit(glyph_surf, glyph_rect)
    except Exception as e:
        # Font system not initialized or glyph not in font fallback chain.
        # Coin still works without the glyph -- just slightly less coin-y.
        print(f"[coin_overlay] WARNING failed to render Euro glyph: {e}")

    return surf


# Module-level sprite cache. Built lazily on first draw() call so
# module import doesn't fail if pygame isn't initialized yet.
_SPRITE = None


def _get_sprite():
    global _SPRITE
    if _SPRITE is None:
        _SPRITE = _build_gold_sprite()
    return _SPRITE


def _project(world_pt, inv_matrix, fx, fy, cx_img, cy_img):
    """Project a 3-tuple world point into screen (u, v, forward).
    Returns None if the point is behind the camera or beyond
    MAX_FORWARD_M. forward is the camera-space depth, returned so
    callers can size the sprite (closer = bigger)."""
    cam = inv_matrix @ np.array([world_pt[0], world_pt[1], world_pt[2], 1.0])
    forward = float(cam[0])
    if forward <= MIN_FORWARD_M or forward > MAX_FORWARD_M:
        return None
    u = fx * (cam[1] / forward) + cx_img
    v = fy * (-cam[2] / forward) + cy_img
    return (u, v, forward)


def draw(display, stream, coins, ego_xy, width, height, fov_deg):
    """Draw the AR coin overlay.

    coins: iterable of dicts with x, y, z (and optionally other
           fields). Caller filters by lap / collection state.
           We additionally apply a euclidean range filter here.
    ego_xy: (ego_x, ego_y) tuple in world coordinates.

    No-op if there's no camera frame yet or no coins in range."""
    if stream.last_transform is None:
        return
    if not coins:
        return

    fx = width / (2 * math.tan(math.radians(fov_deg / 2)))
    fy = fx
    cx_img, cy_img = width / 2, height / 2
    inv = np.array(stream.last_transform.get_inverse_matrix())

    sprite = _get_sprite()

    # Spin: scale_x_factor cycles between +1 and -1 at ROTATION_HZ.
    # Magnitude = how foreshortened the disc is; sign = which face is
    # showing. We mirror the sprite horizontally when sign flips so
    # the Euro glyph reads "from the back" during the second half of
    # the rotation cycle.
    phase = (time.monotonic() * ROTATION_HZ) * 2.0 * math.pi
    scale_x_factor = math.cos(phase)

    if abs(scale_x_factor) < ROTATION_MIN_VISIBLE_SCALE:
        # Edge-on; don't bother rendering. Visually one missing frame.
        return

    # Pre-flip for the "back face" half so the glyph reads mirrored.
    if scale_x_factor < 0:
        spinning_base = pygame.transform.flip(sprite, True, False)
    else:
        spinning_base = sprite

    abs_scale_x = abs(scale_x_factor)

    # Apply fixed alpha. No more shimmer / tint -- the rotation is
    # the only animation.
    spinning_base = spinning_base.copy()
    spinning_base.set_alpha(COIN_ALPHA)

    overlay = pygame.Surface((width, height), pygame.SRCALPHA)

    ego_x, ego_y = ego_xy
    pending = []
    for c in coins:
        cx_w = float(c["x"])
        cy_w = float(c["y"])
        cz_w = float(c.get("z", 0.0)) + COIN_FLOAT_HEIGHT_M

        if math.hypot(cx_w - ego_x, cy_w - ego_y) > COIN_VISIBILITY_RANGE_M:
            continue

        sp = _project((cx_w, cy_w, cz_w), inv, fx, fy, cx_img, cy_img)
        if sp is None:
            continue
        u, v, depth = sp

        size_px = max(8, int(2 * COIN_RADIUS_M * fx / depth))
        size_px = min(size_px, 200)
        pending.append((depth, u, v, size_px))

    pending.sort(key=lambda t: -t[0])

    for depth, u, v, size_px in pending:
        # Horizontal scale is `abs_scale_x * size_px`; vertical is full
        # size_px. Result: an ellipse-shape projection of a rotating
        # disc.
        width_px = max(1, int(size_px * abs_scale_x))
        scaled = pygame.transform.smoothscale(
            spinning_base, (width_px, size_px),
        )
        rect = scaled.get_rect()
        rect.center = (int(round(u)), int(round(v)))
        overlay.blit(scaled, rect)

    display.blit(overlay, (0, 0))


# =========================================================================
# Counter rendering -- pattern-matches streak_indicator.py's
# draw_counter / draw_burst split, but tuned for "frequent small pops"
# rather than the streak system's "rare big banner".
# =========================================================================

COUNTER_TEXT_COLOR = (255, 220, 60)        # gold, matches the streak burst
COUNTER_SHADOW_COLOR = (0, 0, 0)
# PVHA side-icon column at 2x (2026-08-17); absolute px, never width
# fractions (32:9 recording screen).
COUNTER_FONT_SIZE = 36                      # 4 px larger than the streak
                                            # counter; coins are a "louder"
                                            # signal in this event.
COUNTER_X_FROM_RIGHT_PX = 22
COUNTER_Y_PX = 504                          # below the streak slot (y=462)

POP_DURATION_S = 0.6
POP_PEAK_SCALE = 1.5                        # 50 percent larger at the apex
POP_PEAK_COLOR = (255, 245, 120)            # near-white-gold at the apex


_counter_font_cache = {}


def _counter_font_for(size):
    """Cached SysFont. The size key is `int(COUNTER_FONT_SIZE * scale)`,
    so the cache fills up with a small handful of sizes (the pop
    animation produces roughly POP_DURATION_S * FPS distinct sizes)."""
    if size not in _counter_font_cache:
        _counter_font_cache[size] = pygame.font.SysFont(
            "arial", size, bold=True,
        )
    return _counter_font_cache[size]


def draw_counter(display, coin_count, sim_time_s, last_pickup_at_s):
    """Persistent 'Coins: N' under the streak counter. While inside
    the POP_DURATION_S window after a pickup, the number briefly
    enlarges and brightens to draw the eye. Outside the pop, it
    renders at the default size/color.

    No-op if coin_count == 0 AND we're not inside a pop -- avoids
    putting the label up before the participant has collected
    anything."""
    elapsed = sim_time_s - last_pickup_at_s

    in_pop = (0.0 <= elapsed < POP_DURATION_S)
    if coin_count <= 0 and not in_pop:
        return

    if in_pop:
        # Triangle wave: scale up the first half, down the second half.
        # Color similarly: from base gold to peak color and back.
        progress = elapsed / POP_DURATION_S          # 0..1
        if progress < 0.5:
            t = progress * 2                          # 0..1 (ramp up)
        else:
            t = (1.0 - progress) * 2                  # 1..0 (ramp down)
        scale = 1.0 + (POP_PEAK_SCALE - 1.0) * t
        # Color lerp from base to peak.
        cr = int(COUNTER_TEXT_COLOR[0]
                 + t * (POP_PEAK_COLOR[0] - COUNTER_TEXT_COLOR[0]))
        cg = int(COUNTER_TEXT_COLOR[1]
                 + t * (POP_PEAK_COLOR[1] - COUNTER_TEXT_COLOR[1]))
        cb = int(COUNTER_TEXT_COLOR[2]
                 + t * (POP_PEAK_COLOR[2] - COUNTER_TEXT_COLOR[2]))
        color = (cr, cg, cb)
    else:
        scale = 1.0
        color = COUNTER_TEXT_COLOR

    font = _counter_font_for(int(COUNTER_FONT_SIZE * scale))
    msg = f"Coins: {coin_count}"
    text = font.render(msg, True, color)
    shadow = font.render(msg, True, COUNTER_SHADOW_COLOR)
    rect = text.get_rect()
    rect.right = display.get_width() - COUNTER_X_FROM_RIGHT_PX
    rect.top = COUNTER_Y_PX
    display.blit(shadow, rect.move(2, 2))
    display.blit(text, rect)
