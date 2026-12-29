"""
engine_audio_bench.py — interactive test bench for the engine sound layer.
NO CARLA, NO ROS: pygame only. The G29 is read directly via pygame.joystick
(analog pedals — the whole point of the "throttle" rev-mode experiment);
keyboard works as fallback. A toy longitudinal model integrates speed from
throttle/brake so the "speed" rev mode behaves like a real drive.

Run (on the workstation, speakers on):
    cd Scenarios
    python Test/engine_audio_bench.py
    python Test/engine_audio_bench.py --throttle-axis 1 --brake-axis 2

Controls:
    G29 pedals / steering      analog throttle, brake, steer
    W / Up                     keyboard throttle (hold Shift = full)
    S / Down / Space           keyboard brake
    A / D                      keyboard steer (for the tire-skid gate)
    M                          toggle REV_MODE  speed <-> throttle (live)
    [ / ]                      throttle-mode pedal weight -/+ 0.05
    engine-set DROPDOWN        top-right; click to open, click a set to
                               hot-swap (E cycles from the keyboard).
                               Sets = assets/audio/engine/manifest*.json
    Esc / Q                    quit

HUD shows raw joystick axes — if the pedals map to different axes on your
setup, read the numbers while pressing each pedal and pass
--throttle-axis/--brake-axis accordingly (G29 separate-pedals mode on
Linux is usually steer=0, clutch=1, throttle=2, brake=3; released=+1,
floored=-1).

--selftest runs 180 synthetic frames headless (SDL dummy drivers) and
exits — CI-style smoke test, no window or speakers needed.
"""

import argparse
import sys
from pathlib import Path

import pygame

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common import audio                          # noqa: E402
from common import engine_audio                   # noqa: E402

# Toy longitudinal model: full throttle tops out ~120 km/h, 0.5 -> ~60.
ACCEL_KMH_S = 30.0
BRAKE_KMH_S = 60.0
DRAG_PER_S = 0.25

BAR_W = 260


def pedal01(raw):
    """G29 axis: +1 released .. -1 floored -> 0..1."""
    return max(0.0, min(1.0, (1.0 - raw) / 2.0))


def discover_engine_sets():
    """[(label, manifest_path)] for every manifest*.json in the engine
    assets dir. manifest.json (the set the SCENARIOS load) sorts first."""
    import json
    eng_dir = audio.ASSETS_ROOT / "engine"
    sets = []
    for p in sorted(eng_dir.glob("manifest*.json")):
        try:
            label = (json.loads(p.read_text()) or {}).get("_name") or p.stem
        except Exception:
            label = p.stem
        if p.name == "manifest.json":
            label += "  [scenario]"
            sets.insert(0, (label, p))
        else:
            sets.append((label, p))
    return sets


class Dropdown:
    """Minimal click dropdown: closed box shows the selection; click opens
    the option list; click an option (or E-cycle) changes selection."""

    def __init__(self, rect, options, index=0):
        self.rect = pygame.Rect(rect)
        self.options = options          # list of labels
        self.index = index
        self.open = False

    def handle_click(self, pos):
        """Returns the newly selected index, or None if unchanged."""
        if self.rect.collidepoint(pos):
            self.open = not self.open
            return None
        if self.open:
            for i in range(len(self.options)):
                r = self.rect.move(0, (i + 1) * self.rect.height)
                if r.collidepoint(pos):
                    self.open = False
                    if i != self.index:
                        self.index = i
                        return i
                    return None
            self.open = False
        return None

    def cycle(self):
        self.index = (self.index + 1) % len(self.options)
        self.open = False
        return self.index

    def draw(self, surf, font):
        pygame.draw.rect(surf, (35, 40, 55), self.rect)
        pygame.draw.rect(surf, (60, 220, 255), self.rect, 1)
        surf.blit(font.render(self.options[self.index][:30], True,
                              (230, 230, 230)),
                  (self.rect.x + 6, self.rect.y + 3))
        surf.blit(font.render("v", True, (60, 220, 255)),
                  (self.rect.right - 16, self.rect.y + 3))
        if self.open:
            for i, label in enumerate(self.options):
                r = self.rect.move(0, (i + 1) * self.rect.height)
                hot = (i == self.index)
                pygame.draw.rect(surf, (50, 58, 78) if hot else (28, 32, 44), r)
                pygame.draw.rect(surf, (60, 220, 255), r, 1)
                surf.blit(font.render(label[:30], True, (230, 230, 230)),
                          (r.x + 6, r.y + 3))


def draw_bar(surf, font, x, y, label, value, color=(60, 220, 255)):
    surf.blit(font.render(f"{label:<14}{value:5.2f}", True, (230, 230, 230)),
              (x, y))
    pygame.draw.rect(surf, (50, 50, 60), (x + 190, y + 2, BAR_W, 12))
    pygame.draw.rect(surf, color,
                     (x + 190, y + 2, int(BAR_W * max(0.0, min(1.0, value))), 12))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--throttle-axis", type=int, default=2)
    p.add_argument("--brake-axis", type=int, default=3)
    p.add_argument("--steer-axis", type=int, default=0)
    p.add_argument("--selftest", action="store_true",
                   help="180 synthetic frames headless, then exit")
    args = p.parse_args()

    if args.selftest:
        import os
        os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

    pygame.mixer.pre_init(audio.AUDIO_SR, -16, 2, 512)
    pygame.init()
    if not audio.init():
        sys.exit(1)
    engine_sets = discover_engine_sets()
    if not engine_sets:
        sys.exit("no manifest*.json in assets/audio/engine/")
    print("[bench] engine sets: " + ", ".join(lbl for lbl, _ in engine_sets))
    engine = engine_audio.EngineAudio(manifest_path=engine_sets[0][1])
    if not engine.ok:
        sys.exit("engine assets missing — check assets/audio/engine/manifest.json")

    def switch_set(idx):
        nonlocal engine
        engine.stop()
        label, path = engine_sets[idx]
        engine = engine_audio.EngineAudio(manifest_path=path)
        print(f"[bench] engine set -> {label}")

    joy = None
    if not args.selftest and pygame.joystick.get_count() > 0:
        joy = pygame.joystick.Joystick(0)
        joy.init()
        print(f"[bench] joystick: {joy.get_name()} ({joy.get_numaxes()} axes)")
    else:
        print("[bench] no joystick — keyboard mode (W/S/A/D, Shift=full throttle)")

    # Keyboard mapping: use the SCENARIOS' OWN input code (common/ego.py —
    # THROTTLE_LEVEL, Shift boost, ramped steer with return-to-center) so the
    # bench feels identical to driving in-study and can never drift from it.
    class _Control:      # minimal carla.VehicleControl stand-in
        throttle = 0.0
        brake = 0.0
        steer = 0.0

    kb_control = _Control()
    try:
        from common import ego as ego_mod

        def keyboard_update(ctrl, keys):
            ego_mod.apply_keyboard_control_no_send(ctrl, keys,
                                                   wheel_active=False)
        print("[bench] keyboard mapping from common/ego.py (same as scenarios)")
    except Exception as e:
        # carla module not importable in this env — mirror ego.py's logic
        # (keep these numbers in sync with common/ego.py by hand).
        print(f"[bench] common/ego.py unavailable ({e}); using mirrored mapping")

        def keyboard_update(ctrl, keys):
            boost = keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT]
            if keys[pygame.K_UP] or keys[pygame.K_w]:
                ctrl.throttle, ctrl.brake = (1.0 if boost else 0.5), 0.0
            elif keys[pygame.K_DOWN] or keys[pygame.K_s] or keys[pygame.K_SPACE]:
                ctrl.throttle, ctrl.brake = 0.0, 1.0
            else:
                ctrl.throttle, ctrl.brake = 0.0, 0.0
            left = keys[pygame.K_LEFT] or keys[pygame.K_a]
            right = keys[pygame.K_RIGHT] or keys[pygame.K_d]
            if left and not right:
                ctrl.steer = max(ctrl.steer - 0.005, -0.7)
            elif right and not left:
                ctrl.steer = min(ctrl.steer + 0.005, 0.7)
            elif ctrl.steer > 0:
                ctrl.steer = max(0.0, ctrl.steer - 0.02)
            elif ctrl.steer < 0:
                ctrl.steer = min(0.0, ctrl.steer + 0.02)

    display = pygame.display.set_mode((700, 430))
    pygame.display.set_caption("engine audio bench (no CARLA)")
    font = pygame.font.SysFont("monospace", 15)
    clock = pygame.time.Clock()
    dropdown = Dropdown((420, 40, 264, 22), [lbl for lbl, _ in engine_sets])

    speed_kmh, frame = 0.0, 0
    running = True
    while running:
        dt = clock.tick(60) / 1000.0
        frame += 1
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT or (
                    ev.type == pygame.KEYDOWN and ev.key in (pygame.K_ESCAPE,
                                                             pygame.K_q)):
                running = False
            elif ev.type == pygame.KEYDOWN and ev.key == pygame.K_m:
                engine_audio.REV_MODE = ("throttle"
                                         if engine_audio.REV_MODE == "speed"
                                         else "speed")
                print(f"[bench] REV_MODE -> {engine_audio.REV_MODE}")
            elif ev.type == pygame.KEYDOWN and ev.key == pygame.K_LEFTBRACKET:
                engine_audio.THR_MODE_THROTTLE_W = max(
                    0.0, engine_audio.THR_MODE_THROTTLE_W - 0.05)
                print(f"[bench] pedal weight {engine_audio.THR_MODE_THROTTLE_W:.2f}")
            elif ev.type == pygame.KEYDOWN and ev.key == pygame.K_RIGHTBRACKET:
                engine_audio.THR_MODE_THROTTLE_W = min(
                    1.0, engine_audio.THR_MODE_THROTTLE_W + 0.05)
                print(f"[bench] pedal weight {engine_audio.THR_MODE_THROTTLE_W:.2f}")
            elif ev.type == pygame.KEYDOWN and ev.key == pygame.K_e:
                switch_set(dropdown.cycle())
            elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
                picked = dropdown.handle_click(ev.pos)
                if picked is not None:
                    switch_set(picked)

        keys = pygame.key.get_pressed()
        if args.selftest:
            # Synthetic sweep: ramp throttle up then brake down.
            thr = min(1.0, frame / 90.0) if frame <= 120 else 0.0
            brk = 0.0 if frame <= 120 else 1.0
            steer = 0.0
            if frame >= 180:
                running = False
        elif joy is not None:
            thr = pedal01(joy.get_axis(args.throttle_axis))
            brk = pedal01(joy.get_axis(args.brake_axis))
            steer = joy.get_axis(args.steer_axis)
            # keyboard may override on top (useful with wheel connected)
            if keys[pygame.K_w] or keys[pygame.K_UP]:
                thr = 1.0 if (keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT]) else 0.5
        else:
            keyboard_update(kb_control, keys)
            thr = kb_control.throttle
            brk = kb_control.brake
            steer = kb_control.steer

        # Toy physics.
        speed_kmh += (ACCEL_KMH_S * thr - BRAKE_KMH_S * brk
                      - DRAG_PER_S * speed_kmh) * dt
        speed_kmh = max(0.0, speed_kmh)

        engine.update(dt, speed_kmh, thr, brk, steer)
        audio.update()

        # HUD
        display.fill((12, 14, 20))
        y = 16
        hdr = (f"REV_MODE={engine_audio.REV_MODE}   [M] toggle   "
               f"pedal weight={engine_audio.THR_MODE_THROTTLE_W:.2f} [ ]")
        display.blit(font.render(hdr, True, (255, 210, 90)), (16, y)); y += 28
        draw_bar(display, font, 16, y, "speed/120", speed_kmh / 120.0,
                 (120, 240, 120)); y += 22
        draw_bar(display, font, 16, y, "throttle", thr); y += 22
        draw_bar(display, font, 16, y, "brake", brk, (240, 110, 110)); y += 22
        draw_bar(display, font, 16, y, "steer |x|", abs(steer)); y += 30
        draw_bar(display, font, 16, y, "REV", engine._rev,
                 (255, 180, 40)); y += 26
        for role in ("engine_idle", "engine_mid", "engine_high",
                     "tire_skid", "brake_squeal", "wind_loop"):
            if role in engine._chan:
                draw_bar(display, font, 16, y, role, engine.vol[role]); y += 22
        y += 8
        display.blit(font.render(
            f"speed {speed_kmh:6.1f} km/h", True, (230, 230, 230)), (16, y))
        y += 26
        if joy is not None:
            axes = "  ".join(f"a{i}:{joy.get_axis(i):+.2f}"
                             for i in range(min(joy.get_numaxes(), 6)))
            display.blit(font.render(f"raw axes  {axes}", True,
                                     (140, 150, 170)), (16, y))
        display.blit(font.render("engine set [E]", True, (140, 150, 170)),
                     (420, 22))
        dropdown.draw(display, font)   # last -> expanded list is on top
        pygame.display.flip()

    engine.stop()
    audio.stop_all()
    pygame.quit()
    if args.selftest:
        print(f"[bench] selftest OK — {frame} frames, "
              f"final speed {speed_kmh:.1f} km/h")


if __name__ == "__main__":
    main()
