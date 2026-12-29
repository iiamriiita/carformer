"""
audio_bench.py — QA the audio system without CARLA.

Loads every entry in assets/audio/sounds.yaml, every clip referenced by
the per-event voice manifests (assets/audio/voice/*/manifest.json), plus
the engine manifest, then (unless --load-only) plays each registry sound
in sequence, runs an ambience crossfade, and sweeps the engine layer
0->full rev so you can hear the idle/mid/high blend. Voice clips are
load-verified only (they'd take minutes to play; use intro_preview.py or
a real run to hear them in context).

Run on the workstation (speakers):  python Test/audio_bench.py
Headless smoke test (no device):    SDL_AUDIODRIVER=dummy python Test/audio_bench.py --load-only
"""

import argparse
import json
import sys
import time
from pathlib import Path

import pygame

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common import audio                          # noqa: E402
from common.engine_audio import EngineAudio       # noqa: E402


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--load-only", action="store_true",
                   help="verify every asset loads; play nothing")
    args = p.parse_args()

    pygame.mixer.pre_init(audio.AUDIO_SR, -16, 2, 512)
    pygame.init()
    if not audio.init():
        sys.exit(1)

    registry = audio._manager._load_registry()
    failures = []
    for name in sorted(registry):
        snd = audio._manager._sound(name)
        if snd is None:
            failures.append(name)
            continue
        print(f"  ok  {name:<24} {snd.get_length():5.2f}s")
        if not args.load_only:
            print(f"  ▶  {name}")
            audio.play(name)
            time.sleep(min(snd.get_length() + 0.3, 3.0))

    # Per-event voice clips: load-verify every file each manifest
    # references — banners / practice / completion / phases /
    # extra_phases (PVHA) and one_shots (NVHA's named trigger clips).
    voice_root = audio.ASSETS_ROOT / "voice"
    n_voice = 0
    for man_path in sorted(voice_root.glob("*/manifest.json")):
        event_id = man_path.parent.name
        man = json.loads(man_path.read_text(encoding="utf-8"))
        refs = set()
        for row in man.get("banners") or []:
            if row.get("clip"):
                refs.add(row["clip"])
        for v in (man.get("practice") or {}).values():
            if v:
                refs.add(v)
        comp = man.get("completion") or {}
        if comp.get("clip"):
            refs.add(comp["clip"])
        for key in ("phases", "extra_phases"):
            for row in man.get(key) or []:
                if row.get("clip"):
                    refs.add(row["clip"])
        for row in (man.get("one_shots") or {}).values():
            if isinstance(row, dict) and row.get("clip"):
                refs.add(row["clip"])
        for clip in sorted(refs):
            rel = audio.voice_clip(event_id, clip)
            snd = audio._manager._sound(rel)
            if snd is None:
                failures.append(rel)
                continue
            n_voice += 1
            print(f"  ok  {rel:<32} {snd.get_length():5.2f}s")
    print(f"  voice clips loaded: {n_voice}")

    engine = EngineAudio()
    if engine.ok and not args.load_only:
        print("  ▶  engine sweep (0 -> full rev over 6s)")
        t0 = time.time()
        while time.time() - t0 < 6.0:
            frac = (time.time() - t0) / 6.0
            engine.update(0.016, speed_kmh=frac * 60.0, throttle=frac,
                          brake=0.0, steer=0.0)
            time.sleep(0.016)
        engine.stop()

    if not args.load_only:
        print("  ▶  ambience crossfade rain_light -> rain_heavy")
        audio.ambience("ambience_rain_light", fade_ms=500)
        time.sleep(2.5)
        audio.ambience("ambience_rain_heavy", fade_ms=1500)
        time.sleep(3.0)
        audio.stop_ambience(500)
        time.sleep(0.8)

    audio.stop_all()
    pygame.quit()
    if failures:
        print(f"\nFAILED to load: {failures}")
        sys.exit(1)
    print(f"\nAll {len(registry)} registry sounds + {n_voice} voice clips "
          f"loaded" + (" (load-only)" if args.load_only else
                       " (registry played)") + ".")


if __name__ == "__main__":
    main()
