"""
hud_cluster.py — bottom-edge "head-up display" instrument panel.

Screen-space overlay (not AR). Replaces the top-right minimap + speed-limit
sign + current-speed dial with ONE translucent sci-fi panel standing on the
bottom edge of the screen, from the left towards centre-left. Modules, left
to right:

     ╭────────────╮
     │ ┌        ┐ ╰─╮__________________________________
     │   minimap    │   ( 60 )   ┊    52    ┊   (R)    ‾‾╲_
     │ └        ┘   │            ┊   KM/H   ┊             ╲
    ━┷━━━━━━━━━━━━━━┷━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┷━  ← screen edge

Silhouette: a tall section sized to the map, a smooth S-curve down to a
long lower "tail" (about two-thirds of the map height) that runs to
`tail_end_px` (centre-left) and ends in a curved fin. Glass
and edge glow fade out along the tail. Tail modules (limit sign, live
speed, reverse indicator) are spread evenly along it.

A module the current event does not use is left out and the rest close
up — evenly re-spread, never an empty slot. Without a map the panel is
just the tail.

The limit sign is the same German sign as `speed_limit_sign.draw` (reused)
and the map is `minimap.render()` (the same panel the corner used to
show), so both read identically across quadrants.

Reverse indicator: a ring with a bold "R"; grey when reverse is off,
glowing green when it is on (`reverse=` argument to draw()).

Opt-in per quadrant via a `hud:` block in the quadrant config.yaml, applied
once at startup by run_segment.py through `configure()`. Enabling it DOCKS
the minimap (minimap.DOCKED): the corner draw becomes a no-op and the map
appears only here. Handlers must therefore call `draw()` with `map_pose`
whenever they show a minimap — BASELINE's three handlers do; no other
quadrant has the block yet.
"""

import pygame

from common.overlays import minimap, speed_limit_sign


# ── config (module-level, set once by configure()) ─────────────────────────

ENABLED = False
SCALE = 1.0                  # 1.0 = sized for a 1080 px tall display
LEFT_MARGIN_PX = 164         # panel left edge from the screen's left edge
                             # (164 px = 2 in on the 1193 mm / 3840 px G95SD)
BOTTOM_MARGIN_PX = 0         # 0 = panel stands on the screen's bottom edge
TAIL_END_PX = 1536           # tail tip x in px (40 % of the 3840 px study
                             # panel: centre-left, not centre). Absolute px,
                             # never a width fraction (32:9 rule).
PANEL_ALPHA = 175            # 0..255 opacity of the dark glass (left end)
SHOW_REVERSE = True          # reverse-gear indicator module
SHOW_AUTOMATION = True       # "AUTOMATION ON/OFF" badge module

# Reference geometry at SCALE 1.0 (the minimap keeps its own size_px from
# the `minimap:` block — it is not scaled here).
_REF_TAIL_H = 210            # tail height (map section is ~330 at size 300)
_REF_SPEED_FONT_PX = 118
_REF_UNIT_FONT_PX = 22
_REF_SIGN_DIAMETER = 116
_REF_REV_DIAMETER = 100
_REF_REV_FONT_PX = 56
_REF_AUTO_W = 190            # automation badge
_REF_AUTO_H = 92
_REF_AUTO_LABEL_PX = 17
_REF_AUTO_STATE_PX = 40
_REF_STAT_LABEL_PX = 22      # neon counters above the tail
_REF_STAT_VALUE_PX = 64
_REF_STAT_GAP = 54
_REF_STAT_LIFT = 10          # gap between tail top and counter baseline
_REF_RING_D = 176            # banded speed ring (PVHA speedometer)
_REF_RING_SPEED_PX = 84
_REF_ETA_PX = 30             # ETA readout above the map section
ETA_COLOR = (255, 225, 60)   # matches the minimap ETA strip's yellow
_REF_PAD_X = 20              # panel edge -> map
_REF_PAD_Y = 14              # map section top/bottom padding
_REF_CURVE_W = 80            # horizontal run of the tall->tail S-curve
_REF_FIN_W = 130             # horizontal run of the curved tail tip
_REF_CORNER_R = 26           # rounded top-left corner of the map section
_REF_BRACKET = 22            # minimap corner-bracket arm length

ACCENT = (70, 190, 255)      # cool cyan, sits next to the minimap's blue
TEXT_WHITE = (240, 248, 255)
PANEL_RGB = (4, 8, 14)
REV_OFF = (120, 128, 140)
REV_ON = (60, 225, 110)

_font_cache = {}
_panel_cache = {}


def configure(cfg):
    """Apply the `hud:` block from the quadrant config.yaml.

    Keys (all optional; the block itself is what opts a quadrant in):
      position:           "bottom" (default) enables the panel; "corner"
                          disables it (historical top-right widgets).
      left_margin_px:     panel left edge from the screen's left edge
                          (default 164 = 2 inches on the 32:9 study panel).
      tail_end_px:        tail tip x in px (default 1536 = centre-left
                          on the 3840 px panel). Grows further only if
                          the modules need it.
      bottom_margin_px:   gap above the screen's bottom edge (default 0 =
                          flush). Raise it if the wheel rim hides the panel.
      scale:              tail / sign / speed size multiplier (default 1).
                          The map size comes from `minimap: size_px`.
      panel_alpha:        0..255 glass opacity (default 175; 0 = edges only).
      show_reverse:       reverse-gear indicator (default true).
      show_automation:    AUTOMATION ON/OFF badge (default true).
    """
    global ENABLED, SCALE, LEFT_MARGIN_PX, BOTTOM_MARGIN_PX, PANEL_ALPHA
    global TAIL_END_PX, SHOW_REVERSE, SHOW_AUTOMATION
    if not isinstance(cfg, dict):
        return
    position = str(cfg.get("position", "bottom")).lower()
    ENABLED = position != "corner"
    SCALE = max(0.25, float(cfg.get("scale", SCALE)))
    LEFT_MARGIN_PX = max(0, int(cfg.get("left_margin_px", LEFT_MARGIN_PX)))
    BOTTOM_MARGIN_PX = max(0, int(cfg.get("bottom_margin_px",
                                          BOTTOM_MARGIN_PX)))
    TAIL_END_PX = max(0, int(cfg.get("tail_end_px", TAIL_END_PX)))
    PANEL_ALPHA = max(0, min(255, int(cfg.get("panel_alpha", PANEL_ALPHA))))
    SHOW_REVERSE = bool(cfg.get("show_reverse", SHOW_REVERSE))
    SHOW_AUTOMATION = bool(cfg.get("show_automation", SHOW_AUTOMATION))
    minimap.DOCKED = ENABLED


def _px(ref):
    return max(1, int(round(ref * SCALE)))


def _font(size):
    if size not in _font_cache:
        _font_cache[size] = pygame.font.SysFont("arial", size, bold=True)
    return _font_cache[size]


def _rgba(rgb, a):
    return (rgb[0], rgb[1], rgb[2], max(0, min(255, int(a))))


# ── geometry helpers ───────────────────────────────────────────────────────

def _bezier(p0, p1, p2, p3, n=18):
    """Sampled cubic Bézier, excluding p0 (caller already has it)."""
    out = []
    for i in range(1, n + 1):
        t = i / n
        u = 1.0 - t
        x = u**3 * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t**3 * p3[0]
        y = u**3 * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t**3 * p3[1]
        out.append((x, y))
    return out


def _silhouette(w, h, tall_w, tail_h):
    """Open outline of the panel's top + sides, bottom-left to
    bottom-right (the bottom is the screen edge when flush). tall_w == 0
    means no map section: the panel is just the tail."""
    r, b = w - 1, h - 1
    tail_top = b - tail_h
    fin = _px(_REF_FIN_W)
    pts = []
    if tall_w > 0:
        cr, cw = _px(_REF_CORNER_R), _px(_REF_CURVE_W)
        pts += [(0, b), (0, cr)]
        pts += _bezier((0, cr), (0, cr * 0.45), (cr * 0.45, 0), (cr, 0), 8)
        pts.append((tall_w, 0))
        # Smooth S-curve from the map section down to the tail.
        pts += _bezier((tall_w, 0), (tall_w + cw * 0.55, 0),
                       (tall_w + cw * 0.45, tail_top), (tall_w + cw, tail_top))
    else:
        cr = _px(_REF_CORNER_R)
        pts += [(0, b), (0, tail_top + cr)]
        pts += _bezier((0, tail_top + cr), (0, tail_top + cr * 0.45),
                       (cr * 0.45, tail_top), (cr, tail_top), 8)
    # Long flat tail top, then a curved fin sweeping down to the tip.
    pts.append((r - fin, tail_top))
    pts += _bezier((r - fin, tail_top), (r - fin * 0.35, tail_top),
                   (r, tail_top + tail_h * 0.45), (r, b))
    return [(int(round(x)), int(round(y))) for x, y in pts]


# ── static panel art (cached per geometry) ─────────────────────────────────

def _build_panel(w, h, tall_w, tail_h, separators_x):
    line = _silhouette(w, h, tall_w, tail_h)
    flush = BOTTOM_MARGIN_PX == 0

    def fade(x):                         # 1 at the left end -> 0.7 at tip
        return 1.0 - 0.3 * (x / max(1, w - 1))

    mask = pygame.Surface((w, h), pygame.SRCALPHA)
    pygame.draw.polygon(mask, (255, 255, 255, 255), line)

    # Glass: fades towards the tail tip, with faint scan lines.
    glass = pygame.Surface((w, h), pygame.SRCALPHA)
    for x in range(w):
        pygame.draw.line(glass, _rgba(PANEL_RGB, PANEL_ALPHA * fade(x)),
                         (x, 0), (x, h - 1))
    # (separate surface + blit: drawing straight onto SRCALPHA would
    # REPLACE the glass alpha on those rows instead of blending.)
    scan = pygame.Surface((w, h), pygame.SRCALPHA)
    for y in range(0, h, 4):
        pygame.draw.line(scan, _rgba(ACCENT, 9), (0, y), (w - 1, y))
    glass.blit(scan, (0, 0))
    glass.blit(mask, (0, 0), special_flags=pygame.BLEND_RGBA_MIN)
    surf = glass

    # Edge: soft glow under a crisp line, both fading along the tail.
    segs = list(zip(line, line[1:]))
    if not flush:
        segs.append((line[-1], line[0]))
    for width, alpha in ((9, 18), (5, 38), (3, 70), (1, 150)):
        for a, b2 in segs:
            k = fade((a[0] + b2[0]) / 2)
            pygame.draw.line(surf, _rgba(ACCENT, alpha * k), a, b2, width)

    # Bright accent stroke over the rounded corner, the map top, the
    # S-curve and the first stretch of the tail — then it fades out.
    t = max(2, _px(3))
    accent_end = (tall_w + _px(_REF_CURVE_W) + _px(220)) if tall_w else _px(260)
    for a, b2 in segs[1:]:
        mx = (a[0] + b2[0]) / 2
        if mx > accent_end:
            break
        k = 1.0 - max(0.0, (mx - accent_end + _px(160)) / _px(160))
        pygame.draw.line(surf, _rgba(ACCENT, 235 * k), a, b2, t)
    # And a short bright flick on the fin.
    fin_segs = segs[-8:-3]
    for a, b2 in fin_segs:
        pygame.draw.line(surf, _rgba(ACCENT, 200), a, b2, t)

    # Inner light line just below the tail top (depth cue).
    tail_top = h - 1 - tail_h
    x0 = (tall_w + _px(_REF_CURVE_W) + _px(14)) if tall_w else _px(30)
    x1 = w - _px(_REF_FIN_W) - _px(10)
    for x in range(x0, max(x0, x1)):
        k = 1.0 - abs((x - x0) / max(1, x1 - x0) - 0.5) * 2.0
        surf.set_at((x, tail_top + _px(7)), _rgba(ACCENT, 55 * k))

    # Module separators: thin vertical lines fading out at both ends.
    pad = _px(30)
    y0, span = tail_top + pad, tail_h - 2 * pad
    for sx in separators_x:
        for i in range(span):
            k = 1.0 - abs(i / max(1, span - 1) - 0.5) * 2.0
            surf.set_at((sx, y0 + i), _rgba(ACCENT, 100 * k * fade(sx)))
    return surf


def _panel(w, h, tall_w, tail_h, separators_x):
    key = (w, h, tall_w, tail_h, tuple(separators_x), PANEL_ALPHA, SCALE,
           BOTTOM_MARGIN_PX)
    surf = _panel_cache.get(key)
    if surf is None:
        if len(_panel_cache) > 16:        # geometry changes are rare
            _panel_cache.clear()
        surf = _build_panel(w, h, tall_w, tail_h, separators_x)
        _panel_cache[key] = surf
    return surf


def _brackets(display, rect, color, arm, t):
    """L-shaped corner brackets framing a module (the minimap)."""
    x0, y0, x1, y1 = rect.left, rect.top, rect.right - 1, rect.bottom - 1
    for (cx, cy, dx, dy) in ((x0, y0, 1, 1), (x1, y0, -1, 1),
                             (x0, y1, 1, -1), (x1, y1, -1, -1)):
        pygame.draw.line(display, color, (cx, cy), (cx + dx * arm, cy), t)
        pygame.draw.line(display, color, (cx, cy), (cx, cy + dy * arm), t)


_rev_cache = {}


def _reverse_badge(d, on):
    key = (d, on)
    surf = _rev_cache.get(key)
    if surf is not None:
        return surf
    glow = _px(12)
    size = d + 2 * glow
    col = REV_ON if on else REV_OFF
    # Drawn 4x oversize and smooth-scaled down: a clean anti-aliased thick
    # ring (stacked gfxdraw.aacircle rings moiré at this size).
    ss = 4
    big = pygame.Surface((size * ss, size * ss), pygame.SRCALPHA)
    c, r = size * ss // 2, d * ss // 2
    if on:                                       # soft outer glow
        steps = 8
        for i in range(steps, 0, -1):
            pygame.draw.circle(big, _rgba(REV_ON, 14 + 6 * (steps - i)),
                               (c, c), r + glow * ss * i // steps)
    pygame.draw.circle(big, _rgba(PANEL_RGB, 210), (c, c), r)
    pygame.draw.circle(big, _rgba(col, 255), (c, c), r,
                       width=max(3, _px(5)) * ss)
    surf = pygame.transform.smoothscale(big, (size, size))
    txt = _font(_px(_REF_REV_FONT_PX)).render(
        "R", True, (235, 255, 240) if on else col)
    surf.blit(txt, txt.get_rect(center=(size // 2, size // 2 + 1)))
    _rev_cache[key] = surf
    return surf


_auto_cache = {}


def _automation_badge(w, h, on):
    """Rounded badge: small spaced 'AUTOMATION' label over a bold ON/OFF.
    Green outline + glow when on, grey when off."""
    key = (w, h, on)
    surf = _auto_cache.get(key)
    if surf is not None:
        return surf
    glow = _px(10)
    sw_, sh_ = w + 2 * glow, h + 2 * glow
    col = REV_ON if on else REV_OFF
    ss = 4
    big = pygame.Surface((sw_ * ss, sh_ * ss), pygame.SRCALPHA)
    rad = _px(18) * ss
    body = pygame.Rect(glow * ss, glow * ss, w * ss, h * ss)
    if on:
        steps = 6
        for i in range(steps, 0, -1):
            g = glow * ss * i // steps
            pygame.draw.rect(big, _rgba(REV_ON, 12 + 7 * (steps - i)),
                             body.inflate(2 * g, 2 * g), border_radius=rad + g)
    pygame.draw.rect(big, _rgba(PANEL_RGB, 210), body, border_radius=rad)
    pygame.draw.rect(big, _rgba(col, 255), body, width=max(3, _px(4)) * ss,
                     border_radius=rad)
    surf = pygame.transform.smoothscale(big, (sw_, sh_))
    label = _font(_px(_REF_AUTO_LABEL_PX)).render(
        "A U T O M A T I O N", True, (200, 210, 220) if on else col)
    state = _font(_px(_REF_AUTO_STATE_PX)).render(
        "ON" if on else "OFF", True, (235, 255, 240) if on else col)
    # Stack by the glyphs' real ink bounds (font line heights include
    # leading that would make the two lines collide or drift).
    lb, sb = label.get_bounding_rect(), state.get_bounding_rect()
    gap = _px(9)
    top = (sh_ - (lb.height + gap + sb.height)) // 2
    surf.blit(label, (sw_ // 2 - lb.width // 2 - lb.x, top - lb.y))
    surf.blit(state, (sw_ // 2 - sb.width // 2 - sb.x,
                      top + lb.height + gap - sb.y))
    _auto_cache[key] = surf
    return surf


_ring_cache = {}


def _draw_speed_ring(display, center, d, speed, rgb):
    """Speed number + KM/H inside a coloured ring with a soft glow — the
    panel's take on PVHA's band-rimmed speedometer."""
    key = (d, tuple(rgb))
    ring = _ring_cache.get(key)
    if ring is None:                 # a handful of band colours → cached
        glow = _px(12)
        size = d + 2 * glow
        ss = 3
        big = pygame.Surface((size * ss, size * ss), pygame.SRCALPHA)
        c, r = size * ss // 2, d * ss // 2
        for i in range(6, 0, -1):
            pygame.draw.circle(big, _rgba(rgb, 10 + 8 * (6 - i)),
                               (c, c), r + glow * ss * i // 6)
        pygame.draw.circle(big, _rgba(PANEL_RGB, 215), (c, c), r)
        pygame.draw.circle(big, _rgba(rgb, 255), (c, c), r,
                           width=max(4, _px(9)) * ss)
        ring = pygame.transform.smoothscale(big, (size, size))
        _ring_cache[key] = ring
    display.blit(ring, ring.get_rect(center=center))
    f = _font(_px(_REF_RING_SPEED_PX))
    num = f.render(str(speed), True, TEXT_WHITE)
    nb = num.get_bounding_rect()
    unit = _font(_px(_REF_UNIT_FONT_PX) - 2).render("K M / H", True, ACCENT)
    ub = unit.get_bounding_rect()
    gap = _px(8)
    top = center[1] - (nb.height + gap + ub.height) // 2
    display.blit(num, (center[0] - nb.width // 2 - nb.x, top - nb.y))
    display.blit(unit, (center[0] - ub.width // 2 - ub.x,
                        top + nb.height + gap - ub.y))


# ── neon counters above the tail ──────────────────────────────────────────

_glow_cache = {}


def _neon_text(text, size, color):
    """Bold text with a soft neon bloom (blurred copies under a bright
    core). Cached per (text, size, colour)."""
    key = (text, size, color)
    surf = _glow_cache.get(key)
    if surf is not None:
        return surf
    if len(_glow_cache) > 256:
        _glow_cache.clear()
    font = _font(size)
    core = font.render(text, True, color)
    pad = max(6, size // 4)
    w, h = core.get_width() + 2 * pad, core.get_height() + 2 * pad
    halo = pygame.Surface((w, h), pygame.SRCALPHA)
    halo.blit(core, (pad, pad))
    # Cheap blur: shrink + grow, twice, at different radii.
    out = pygame.Surface((w, h), pygame.SRCALPHA)
    for k, alpha in ((8, 200), (4, 160)):
        small = pygame.transform.smoothscale(halo, (max(1, w // k),
                                                    max(1, h // k)))
        blur = pygame.transform.smoothscale(small, (w, h))
        blur.fill((255, 255, 255, alpha), special_flags=pygame.BLEND_RGBA_MULT)
        out.blit(blur, (0, 0))
        out.blit(blur, (0, 0))
    # Bright core: colour lifted towards white so it reads as a lit tube.
    hot = tuple(min(255, c + (255 - c) // 2) for c in color)
    out.blit(font.render(text, True, hot), (pad, pad))
    _glow_cache[key] = (out, pad)
    return out, pad


# Screen rect of the last-drawn tail (x0, x1, top_y) — draw_stats() sits on
# it. None until draw() has run once this frame/session.
_last_tail = None


def draw_stats(display, items):
    """Neon counters standing on top of the tail (above the glass, never
    inside it, never above the map). `items` = [(label, value, rgb[, scale]), ...]:
    small spaced label, big glowing value, left-to-right from the start of
    the tail. No-op before draw() has laid the panel out."""
    if _last_tail is None or not items:
        return
    x, _, top_y = _last_tail
    base = top_y - _px(_REF_STAT_LIFT)          # bottom of the row
    lab_font = _font(_px(_REF_STAT_LABEL_PX))
    for item in items:
        label, value, rgb = item[0], item[1], item[2]
        scale = item[3] if len(item) > 3 else 1.0
        vsize = max(8, int(_px(_REF_STAT_VALUE_PX) * scale))
        val, pad = _neon_text(str(value), vsize, rgb)
        lab, lpad = _neon_text(" ".join(str(label).upper()),
                               _px(_REF_STAT_LABEL_PX), rgb)
        val_font = _font(vsize)
        # Label baseline-aligned with the value, to its left.
        vy = base - val_font.get_ascent() - pad
        ly = base - lab_font.get_ascent() - lpad - _px(4)
        display.blit(lab, (x - lpad, ly))
        x += lab.get_width() - 2 * lpad + _px(10)
        display.blit(val, (x - pad, vy))
        x += val.get_width() - 2 * pad + _px(_REF_STAT_GAP)


# ── per-frame draw ─────────────────────────────────────────────────────────

def draw(display, speed_kmh, limit_kmh=0, map_pose=None, reverse=None,
         automation=None, stats=None, map_surf=None, speed_ring=None,
         eta_text=None):
    """Draw the panel.

    speed_kmh  live speed (always shown).
    limit_kmh  <= 0 omits the limit sign.
    map_pose   (ego_x, ego_y, yaw_deg) to show the docked minimap, or None
               to omit it (event has no minimap / map not precomputed yet).
    reverse    True/False = reverse gear engaged; None omits the indicator
               (also omitted when the config sets show_reverse: false).
    automation True/False = automation engaged; None omits the badge (also
               omitted when the config sets show_automation: false).
    stats      optional [(label, value, rgb[, scale]), ...] neon counters
               drawn on top of the tail (see draw_stats) — e.g. PVHA
               lap / streak / coins.
    map_surf   a pre-rendered map surface (NVHA's nav_minimap) instead of
               map_pose → common/overlays/minimap.render().
    speed_ring rgb → the speed sits inside a ring of that colour (PVHA's
               speedometer band cue: the caller picks the band colour and
               does any blinking). None = plain number.
    eta_text   optional text shown just above the map section (NVLA ETA).

    speed_kmh is whatever the event wants the participant to SEE — callers
    with a manipulated speedometer pass the displayed value, not the real.
    """
    global _last_tail
    sw, sh = display.get_size()
    speed_font = _font(_px(_REF_SPEED_FONT_PX))
    unit_font = _font(_px(_REF_UNIT_FONT_PX))
    pad_x, pad_y = _px(_REF_PAD_X), _px(_REF_PAD_Y)
    tail_h = _px(_REF_TAIL_H)

    if map_surf is None and map_pose is not None:
        map_surf = minimap.render(*map_pose, border=False)

    # Tail modules, in order; absent ones simply aren't added.
    mods = []                                        # (kind, w, h)
    if limit_kmh and limit_kmh > 0:
        d = _px(_REF_SIGN_DIAMETER)
        mods.append(("sign", d, d))
    speed = int(round(max(0.0, speed_kmh)))
    # Width fixed for two digits (Arial digits are tabular, so 0..99 never
    # changes it); widens once at 100 km/h, which the baseline never hits.
    if speed_ring is not None:
        d = _px(_REF_RING_D)
        if speed >= 100:
            d += _px(30)
        mods.append(("speed_ring", d, d))
    else:
        speed_w = speed_font.size("88" if speed < 100 else "888")[0]
        mods.append(("speed", speed_w,
                     speed_font.get_ascent() + unit_font.get_height()))
    if SHOW_REVERSE and reverse is not None:
        d = _px(_REF_REV_DIAMETER)
        mods.append(("reverse", d, d))
    if SHOW_AUTOMATION and automation is not None:
        mods.append(("automation", _px(_REF_AUTO_W), _px(_REF_AUTO_H)))

    if map_surf is not None:
        mw, mh = map_surf.get_size()
        tall_w = pad_x + mw + pad_x
        panel_h = max(tail_h, mh + 2 * pad_y)
        content_x0 = tall_w + _px(_REF_CURVE_W)
    else:
        tall_w = 0
        panel_h = tail_h
        content_x0 = _px(_REF_CORNER_R)

    # Tail runs to TAIL_END_PX; never shorter than its
    # modules need (min gap 40 px each side).
    min_gap = _px(40)
    need = content_x0 + sum(m[1] for m in mods) + min_gap * (len(mods) + 1) \
        + _px(_REF_FIN_W)
    panel_w = max(need, TAIL_END_PX - LEFT_MARGIN_PX)
    content_x1 = panel_w - _px(_REF_FIN_W)

    # Spread evenly: equal gaps before, between and after the modules.
    free = (content_x1 - content_x0) - sum(m[1] for m in mods)
    gap = free / (len(mods) + 1)
    xs, seps, x = [], [], content_x0 + gap
    for i, (_, w_, _) in enumerate(mods):
        if i:
            seps.append(int(x - gap / 2))
        xs.append(int(x))
        x += w_ + gap

    panel_x = LEFT_MARGIN_PX
    panel_y = sh - BOTTOM_MARGIN_PX - panel_h
    display.blit(_panel(panel_w, panel_h, tall_w, tail_h, seps),
                 (panel_x, panel_y))

    if map_surf is not None:
        r = map_surf.get_rect(midleft=(panel_x + pad_x, panel_y + panel_h // 2))
        display.blit(map_surf, r)
        _brackets(display, r.inflate(_px(10), _px(10)), ACCENT,
                  _px(_REF_BRACKET), max(2, _px(3)))

    mid_y = panel_y + panel_h - tail_h // 2
    for (kind, w_, h_), mx in zip(mods, xs):
        left = panel_x + mx
        if kind == "sign":
            # speed_limit_sign.draw anchors top-right: convert our box.
            speed_limit_sign.draw(display, limit_kmh, diameter=w_,
                                  margin_x=sw - (left + w_),
                                  margin_y=mid_y - h_ // 2)
        elif kind == "speed":
            cx = left + w_ // 2
            top = mid_y - h_ // 2
            num = speed_font.render(str(speed), True, TEXT_WHITE)
            # Crop the font's internal leading so digits sit on `top`.
            lead = speed_font.get_height() - speed_font.get_ascent()
            display.blit(num, num.get_rect(midtop=(cx, top - lead // 2)))
            unit = unit_font.render("K M / H", True, ACCENT)
            display.blit(unit, unit.get_rect(
                midtop=(cx, top + speed_font.get_ascent())))
        elif kind == "speed_ring":
            _draw_speed_ring(display, (left + w_ // 2, mid_y), w_, speed,
                             speed_ring)
        elif kind == "reverse":
            badge = _reverse_badge(w_, bool(reverse))
            display.blit(badge, badge.get_rect(
                center=(left + w_ // 2, mid_y)))
        else:
            badge = _automation_badge(w_, h_, bool(automation))
            display.blit(badge, badge.get_rect(
                center=(left + w_ // 2, mid_y)))

    if eta_text and map_surf is not None:
        eta, epad = _neon_text(str(eta_text), _px(_REF_ETA_PX), ETA_COLOR)
        display.blit(eta, (panel_x + pad_x - epad,
                           panel_y - _px(8) - eta.get_height() + epad))

    _last_tail = (panel_x + content_x0 + _px(16),
                  panel_x + content_x1,
                  panel_y + panel_h - tail_h)
    if stats:
        draw_stats(display, stats)
