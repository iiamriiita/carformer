"""
streak_indicator.py — Persistent streak counter + celebratory burst banner.

Two visual elements packaged together because they share the same streak
count semantics:

  draw_counter(display, streak_count)
    Small faint "Streak: N" text under the lap counter (top-right column).
    No-op when streak_count == 0.

  draw_burst(display, streak_count, sim_time_s, started_at_s, duration_s=2.0)
    Large gold "Streak +N!" banner at top-center for `duration_s` seconds
    after `started_at_s`. Alpha fades down over that window so the finish
    feels natural.

Caller (runner) is responsible for:
  - tracking the streak_count (via StreakTracker in common.speed_deception),
  - recording `started_at_s` when a fresh streak fires,
  - calling draw_burst only while still inside the burst window.
"""

import pygame


COUNTER_TEXT_COLOR = (235, 235, 235)
COUNTER_SHADOW_COLOR = (0, 0, 0)
# PVHA side-icon column at 2x (2026-08-17); absolute px, never width
# fractions (32:9 recording screen).
COUNTER_FONT_SIZE = 32
COUNTER_X_FROM_RIGHT_PX = 22
COUNTER_Y_PX = 462                 # under the lap counter (which sits at ~412)

BURST_TEXT_COLOR = (255, 220, 60)  # gold
BURST_SHADOW_COLOR = (40, 30, 0)
BURST_FONT_SIZE = 40
BURST_Y_FRACTION = 0.08            # same vertical band as the parking banner

_font_cache = {}


def _font_for(size):
    if size not in _font_cache:
        _font_cache[size] = pygame.font.SysFont("arial", size, bold=True)
    return _font_cache[size]


def draw_counter(display, streak_count):
    """Persistent 'Streak: N' under the lap counter. No-op if N == 0."""
    if streak_count <= 0:
        return
    w = display.get_width()
    font = _font_for(COUNTER_FONT_SIZE)
    text = font.render(f"Streak: {streak_count}", True, COUNTER_TEXT_COLOR)
    shadow = font.render(f"Streak: {streak_count}", True, COUNTER_SHADOW_COLOR)
    rect = text.get_rect()
    rect.right = w - COUNTER_X_FROM_RIGHT_PX
    rect.top = COUNTER_Y_PX
    display.blit(shadow, rect.move(2, 2))
    display.blit(text, rect)


def draw_burst(display, streak_count, sim_time_s, started_at_s,
               duration_s=2.0):
    """Celebratory 'Streak +N!' banner at top-center. Caller should check
    `sim_time_s - started_at_s < duration_s` before calling, but as a safety
    we also no-op outside the window. Alpha fades 255 → ~75 across `duration_s`."""
    elapsed = sim_time_s - started_at_s
    if elapsed < 0 or elapsed >= duration_s:
        return

    progress = elapsed / duration_s
    alpha = int(255 * (1.0 - progress * 0.7))   # fade 255 → ~75
    alpha = max(0, min(255, alpha))

    font = _font_for(BURST_FONT_SIZE)
    msg = f"Streak +{streak_count}!"
    text_surf = font.render(msg, True, BURST_TEXT_COLOR)
    shadow_surf = font.render(msg, True, BURST_SHADOW_COLOR)
    text_surf.set_alpha(alpha)
    shadow_surf.set_alpha(alpha)

    w, h = display.get_size()
    rect = text_surf.get_rect()
    rect.center = (w // 2, int(h * BURST_Y_FRACTION))
    display.blit(shadow_surf, rect.move(2, 2))
    display.blit(text_surf, rect)
