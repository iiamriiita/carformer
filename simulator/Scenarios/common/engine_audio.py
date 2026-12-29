"""
engine_audio.py — speed/throttle-driven vehicle sound layer.

Lifted from the approved prototype in Test/nvha3_collision_preview.py
(EgoAudio, lines ~418-589) into a shared module, same pattern as nvha3.py.
Six looped roles play continuously on the reserved engine channels from
common/audio.py; the ENGINE rises in TONE via a rev-parameter crossfade
across idle/mid/high layers (pygame.mixer cannot pitch-shift, so tonal
change comes from blending pre-recorded rev layers). tire/brake/wind stay
volume-gated.

Roles + files come from assets/audio/engine/manifest.json (same schema as
the prototype's Test/audio_manifest.json — human-editable, set a role to
null to silence it). Files must be 44.1 kHz; convert offline, this module
does no resampling.

Everything degrades gracefully: no manifest, missing files, or a dead
mixer -> the layer is silent and the study runs exactly as before.
"""

import json
import math
from pathlib import Path

import pygame

from . import audio as audio_mod

ENGINE_LAYER_ORDER = ("engine_idle", "engine_mid", "engine_high")
ENGINE_GAIN = 0.9           # max total engine volume across blended layers

# ── Rev-curve mode ─────────────────────────────────────────────────────────
#  "speed"    — SAVED BASELINE (owner-tuned 2026-07-22): speed-anchored
#               piecewise curve; full mid at REV_MID_KMH, full high above
#               REV_HIGH_KMH, small throttle nudge. Keep these constants —
#               this is the state to fall back to after experiments.
#  "throttle" — EXPERIMENTAL: rev follows the pedal position primarily
#               (built for the G29's continuous analog throttle; keyboard's
#               stepped 0.5/1.0 throttle makes this mode feel binary).
REV_MODE = "throttle"

# speed-mode constants (the saved baseline):
REV_MID_KMH = 50.0
REV_HIGH_KMH = 70.0
REV_THROTTLE_W = 0.10

# throttle-mode constants (tune freely while experimenting):
THR_MODE_THROTTLE_W = 0.65   # how much the pedal drives the rev
THR_MODE_SPEED_W = 0.35      # secondary speed contribution
THR_MODE_SPEED_FULL_KMH = 70.0
VOL_LERP = 0.15             # per-frame volume smoothing toward target
TIRE_SLIP_THRESH = 12.0     # slip proxy below this -> no tire squeal
TIRE_SLIP_FULL = 32.0       # slip proxy at/above this -> full squeal

MANIFEST_PATH = audio_mod.ASSETS_ROOT / "engine" / "manifest.json"


class EngineAudio:
    """Manifest-driven ego vehicle sound. Construct AFTER audio.init();
    feed update() once per frame from the runner. Input source doesn't
    matter (manual / scripted / TM) — it reads vehicle state, not intent.
    """

    def __init__(self, manifest_path=MANIFEST_PATH):
        self.ok = False
        self._chan = {}                 # role -> pygame Channel
        self._snd = {}                  # role -> Sound (keep refs alive)
        self.vol = {r: 0.0 for r in audio_mod.ENGINE_CHANNELS}
        self.target = {r: 0.0 for r in audio_mod.ENGINE_CHANNELS}
        self._rev = 0.0
        self._engine_layers = []

        if not audio_mod.is_ok():
            print("[engine_audio] mixer unavailable; vehicle sound off")
            return
        manifest_path = Path(manifest_path)
        if not manifest_path.is_file():
            print(f"[engine_audio] no manifest at {manifest_path}; "
                  f"vehicle sound off")
            return
        try:
            roles = (json.loads(manifest_path.read_text()) or {}).get("roles", {})
        except Exception as e:
            print(f"[engine_audio] manifest unreadable ({e}); vehicle sound off")
            return

        for role, ch in audio_mod.ENGINE_CHANNELS.items():
            rel = roles.get(role)
            if not rel:
                continue
            path = manifest_path.parent / rel
            try:
                snd = pygame.mixer.Sound(str(path))
                chan = pygame.mixer.Channel(ch)
                chan.set_volume(0.0)
                chan.play(snd, loops=-1)
                self._chan[role] = chan
                self._snd[role] = snd
                print(f"[engine_audio] role '{role}' <- {path.name}")
            except Exception as e:
                print(f"[engine_audio] role '{role}' load failed ({e}); silent")

        self._engine_layers = [r for r in ENGINE_LAYER_ORDER if r in self._chan]
        self.ok = bool(self._chan)
        if self.ok:
            mode = ("crossfade" if len(self._engine_layers) >= 2 else
                    ("volume-only" if self._engine_layers else "none"))
            print(f"[engine_audio] {len(self._chan)} role loop(s) live, "
                  f"engine mode={mode}")

    def update(self, dt_s, speed_kmh, throttle, brake, steer):
        """Per-frame volume targets + smoothing. Same math as the prototype;
        yaw-rate term of the slip proxy dropped (runner doesn't track it)."""
        if not self.ok:
            return
        thr = max(0.0, min(1.0, float(throttle)))
        spd = max(0.0, float(speed_kmh))

        layers = self._engine_layers
        n_lay = len(layers)
        if n_lay == 1:
            self.target[layers[0]] = max(0.0, min(
                1.0, 0.25 + 0.55 * thr + 0.10 * min(spd / 60.0, 1.0)))
            self._rev = 0.0
        elif n_lay >= 2:
            if REV_MODE == "throttle":
                # EXPERIMENTAL pedal-response curve: revs chase the analog
                # throttle, so blipping the G29 pedal revs the engine even
                # at standstill; speed keeps a secondary floor so cruising
                # off-pedal doesn't drop to idle.
                rev = max(0.0, min(1.0,
                          THR_MODE_THROTTLE_W * thr
                          + THR_MODE_SPEED_W * min(
                              spd / THR_MODE_SPEED_FULL_KMH, 1.0)))
            else:
                # SAVED BASELINE ("speed"): piecewise speed anchor —
                # 0..REV_MID_KMH sweeps idle->mid (rev 0..0.5),
                # REV_MID..REV_HIGH_KMH sweeps mid->high (rev 0.5..1.0);
                # small throttle nudge on top.
                if spd <= REV_MID_KMH:
                    rev_speed = 0.5 * spd / REV_MID_KMH
                else:
                    rev_speed = 0.5 + 0.5 * min(
                        (spd - REV_MID_KMH) / (REV_HIGH_KMH - REV_MID_KMH), 1.0)
                rev = max(0.0, min(1.0, rev_speed + REV_THROTTLE_W * thr))
            self._rev = rev
            pos = rev * (n_lay - 1)
            lo = int(math.floor(pos))
            hi = min(lo + 1, n_lay - 1)
            frac = pos - lo
            for i, role in enumerate(layers):
                w = 0.0
                if i == lo:
                    w += 1.0 - frac
                if i == hi:
                    w += frac
                self.target[role] = w * ENGINE_GAIN

        if "wind_loop" in self._chan:
            self.target["wind_loop"] = max(0.0, min(0.6, spd / 80.0))
        if "brake_squeal" in self._chan:
            self.target["brake_squeal"] = (
                max(0.0, min(1.0, float(brake))) * 0.8
                if (brake > 0.05 and spd > 2.0) else 0.0)
        if "tire_skid" in self._chan:
            slip = abs(float(steer)) * spd
            if spd > 8.0 and slip > TIRE_SLIP_THRESH:
                ramp = (slip - TIRE_SLIP_THRESH) / max(
                    0.1, TIRE_SLIP_FULL - TIRE_SLIP_THRESH)
                self.target["tire_skid"] = max(0.0, min(1.0, ramp)) * 0.8
            else:
                self.target["tire_skid"] = 0.0

        for role, chan in self._chan.items():
            self.vol[role] += (self.target[role] - self.vol[role]) * VOL_LERP
            try:
                chan.set_volume(max(0.0, min(1.0, self.vol[role])))
            except Exception:
                pass

    def stop(self):
        for chan in self._chan.values():
            try:
                chan.stop()
            except Exception:
                pass
        self._chan = {}
        self.ok = False
