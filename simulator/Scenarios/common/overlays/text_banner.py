"""
text_banner.py — Centered AR-style banner for short participant prompts.

HUD overlay (not AR-projected, but styled to match the AR lane-edges so
all "guidance from the system" cues read as one visual family). The text
itself is in the same neon-cyan as the lane outline, on a deeply-tinted
translucent backing with a matching cyan border, so the participant
learns that the cyan colour means "system instruction".

Used for action prompts like "Please park at the green spot" and the
PVHA_02 completion message.

Map-agnostic and event-agnostic; caller passes the text string and
(optionally) position / size.
"""

import pygame


# Same hue as lane_edges.NEON_BLUE so all system guidance is colour-unified.
NEON_CYAN = (60, 220, 255)

# Translucent dark-cyan-tinted backing — just enough body to keep the text
# legible against varied camera frames, without the opaque-rectangle feel.
BG_COLOR = (5, 18, 28, 130)
BORDER_COLOR = NEON_CYAN + (210,)
TEXT_COLOR = NEON_CYAN
SHADOW_COLOR = (0, 0, 0)             # dropped behind the text for contrast

DEFAULT_FONT_SIZE = 26
DEFAULT_Y_FRACTION = 0.18            # vertical centre as a fraction of display height
PAD_X_PX = 24
PAD_Y_PX = 12
BORDER_PX = 2
SHADOW_OFFSET_PX = 2

_font_cache = {}


def _font_for(size):
    if size not in _font_cache:
        _font_cache[size] = pygame.font.SysFont("arial", size, bold=True)
    return _font_cache[size]


def wrap_text(text, font, max_width):
    lines = []
    for paragraph in text.split('\n'):
        words = paragraph.split(' ')
        current_line = []
        for word in words:
            if not word:
                continue
            test_line = ' '.join(current_line + [word])
            w, h = font.size(test_line)
            if w <= max_width:
                current_line.append(word)
            else:
                if current_line:
                    lines.append(' '.join(current_line))
                current_line = [word]
        if current_line:
            lines.append(' '.join(current_line))
    return lines


def draw(display, text, y_fraction=DEFAULT_Y_FRACTION, font_size=DEFAULT_FONT_SIZE,
         max_width_frac=0.85):
    w, h = display.get_size()
    font = _font_for(font_size)

    # Word-wrap long strings to max_width_frac of the display width (the
    # default preserves the historical 85% cap for all existing call sites).
    max_text_width = int(w * max_width_frac) - 2 * PAD_X_PX
    lines = wrap_text(text, font, max_text_width)

    rendered_lines = []
    rendered_shadows = []
    max_line_w = 0
    total_text_h = 0
    line_spacing = 4

    for line in lines:
        r_shadow = font.render(line, True, SHADOW_COLOR)
        r_line = font.render(line, True, TEXT_COLOR)
        rendered_shadows.append(r_shadow)
        rendered_lines.append(r_line)

        lw, lh = r_line.get_size()
        if lw > max_line_w:
            max_line_w = lw
        total_text_h += lh + line_spacing

    if total_text_h > 0:
        total_text_h -= line_spacing

    bg_w = max_line_w + 2 * PAD_X_PX
    bg_h = total_text_h + 2 * PAD_Y_PX
    bg_x = (w - bg_w) // 2
    bg_y = int(h * y_fraction) - bg_h // 2

    bg = pygame.Surface((bg_w, bg_h), pygame.SRCALPHA)
    bg.fill(BG_COLOR)
    pygame.draw.rect(bg, BORDER_COLOR, bg.get_rect(), BORDER_PX, border_radius=6)
    display.blit(bg, (bg_x, bg_y))

    curr_y = bg_y + PAD_Y_PX
    for r_shadow, r_line in zip(rendered_shadows, rendered_lines):
        line_w, line_h = r_line.get_size()
        line_x = bg_x + (bg_w - line_w) // 2

        display.blit(r_shadow, (line_x + SHADOW_OFFSET_PX, curr_y + SHADOW_OFFSET_PX))
        display.blit(r_line, (line_x, curr_y))

        curr_y += line_h + line_spacing

