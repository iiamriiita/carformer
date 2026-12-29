"""
audio.py — central AudioManager for all quadrants.

CARLA ships no audio (headless server, camera stream = pixels), so every
sound is a client-side asset played through pygame.mixer. This module owns
the one mixer device, a fixed channel layout, and a name->file registry
(assets/audio/sounds.yaml) so handlers trigger sounds by NAME and never
touch pygame.mixer directly.

Channel layout (16 channels, first 9 reserved from find_channel):
    0, 1   ambience A/B — two channels so weather/mood beds CROSSFADE
    2      voice        — spoken prompts; ambience ducks while it plays
    3..8   engine roles — engine_idle/mid/high, tire_skid, brake_squeal,
                          wind_loop (driven by common/engine_audio.py)
    9..15  one-shot SFX — chimes, bangs, warnings via find_channel()

Registry: Scenarios/assets/audio/sounds.yaml maps names to files relative
to Scenarios/assets/audio/. Event YAML `audio:` slots may hold either a
registry NAME or a path relative to the assets root.

Failure policy (matches the overlay convention and nvha3's bang): missing
file, unknown name, or a dead mixer never raises — one warning per name,
then silence. The study must never crash over a sound.

Python 3.10 compatible. Do not import CARLA here.
"""

import json
import threading
from pathlib import Path

import pygame

try:
    import yaml
except Exception:  # pragma: no cover - yaml is a hard dep everywhere else
    yaml = None

AUDIO_SR = 44100
NUM_CHANNELS = 16
RESERVED = 9              # channels 0..8 are managed; find_channel uses 9..15
CH_AMBIENCE_A = 0
CH_AMBIENCE_B = 1
CH_VOICE = 2
ENGINE_CHANNELS = {       # consumed by common/engine_audio.py
    "engine_idle": 3, "engine_mid": 4, "engine_high": 5,
    "tire_skid": 6, "brake_squeal": 7, "wind_loop": 8,
}

AMBIENCE_VOLUME = 0.5     # steady-state ambience level
AMBIENCE_DUCKED = 0.15    # ambience level while a voice line plays
DEFAULT_FADE_MS = 1500

ASSETS_ROOT = Path(__file__).resolve().parents[1] / "assets" / "audio"
REGISTRY_PATH = ASSETS_ROOT / "sounds.yaml"

# Per-event voice-clip convention (PVHA voice-over integration, 2026-08-05):
# assets/audio/voice/<event_id>/ holds the event's spoken clips plus a
# manifest.json (owner-authored in ../Audio Files/clips/, imported verbatim)
# describing banners/practice/completion/phases, plus `one_shots` for
# trigger-bound lines (NVHA, 2026-08-06). voice_manifest() below loads it;
# clips referenced by it resolve through voice_clip() / voice_one_shot().
VOICE_DIR_NAME = "voice"


class _AudioManager:
    def __init__(self):
        self.ok = False
        self._lock = threading.Lock()
        self._registry = {}
        self._cache = {}          # resolved path -> Sound
        self._warned = set()      # names/paths already warned about
        self._amb_active = None   # channel index currently carrying ambience
        self._amb_name = None
        self._voice_chan = None
        self._ducked = False
        self._manifests = {}      # resolved manifest path -> parsed dict/None

    # ── setup ─────────────────────────────────────────────────────────────

    def init(self):
        """Bring up the shared mixer + channel layout. Call BEFORE anything
        plays (run_segment does pre_init before pygame.init, then this).
        Idempotent; safe when a mixer already exists (nvha3's lazy bang)."""
        try:
            if pygame.mixer.get_init() is None:
                pygame.mixer.init(frequency=AUDIO_SR, size=-16, channels=2,
                                  buffer=512)
            pygame.mixer.set_num_channels(NUM_CHANNELS)
            pygame.mixer.set_reserved(RESERVED)
            self.ok = True
        except Exception as e:
            print(f"[audio] mixer init failed ({e}); all game audio disabled")
            self.ok = False
            return False
        self._registry = self._load_registry()
        print(f"[audio] mixer up: {AUDIO_SR}Hz stereo, {NUM_CHANNELS} channels "
              f"({len(self._registry)} registered sound(s))")
        return True

    def _load_registry(self):
        if yaml is None or not REGISTRY_PATH.is_file():
            if not REGISTRY_PATH.is_file():
                print(f"[audio] no registry at {REGISTRY_PATH} — "
                      f"only direct file paths will resolve")
            return {}
        try:
            data = yaml.safe_load(REGISTRY_PATH.read_text()) or {}
            sounds = data.get("sounds") or {}
            return {str(k): str(v) for k, v in sounds.items() if v}
        except Exception as e:
            print(f"[audio] registry load failed ({e}); ignoring it")
            return {}

    # ── resolution / loading ─────────────────────────────────────────────

    def _warn_once(self, key, msg):
        if key not in self._warned:
            self._warned.add(key)
            print(f"[audio] {msg}")

    def _resolve(self, name_or_path):
        """Registry name or assets-root-relative path -> absolute Path or
        None (with a one-shot warning)."""
        if not name_or_path:
            return None
        rel = self._registry.get(str(name_or_path), str(name_or_path))
        path = Path(rel)
        if not path.is_absolute():
            path = ASSETS_ROOT / path
        if not path.is_file():
            self._warn_once(str(name_or_path),
                            f"'{name_or_path}' -> {path} not found; silent")
            return None
        return path

    def _sound(self, name_or_path):
        path = self._resolve(name_or_path)
        if path is None or not self.ok:
            return None
        key = str(path)
        with self._lock:
            snd = self._cache.get(key)
        if snd is not None:
            return snd
        try:
            snd = pygame.mixer.Sound(key)
        except Exception as e:
            self._warn_once(key, f"load failed for {path.name} ({e}); silent")
            return None
        with self._lock:
            self._cache[key] = snd
        return snd

    def duration(self, name_or_path):
        """Length in seconds of a loadable sound, or None (missing file /
        load failure / dead mixer). Callers keep their own fallback — the
        voice manifests carry authored duration_s values for exactly this
        case."""
        snd = self._sound(name_or_path)
        if snd is None:
            return None
        try:
            return float(snd.get_length())
        except Exception:
            return None

    # ── per-event voice manifests ────────────────────────────────────────

    def voice_clip(self, event_id, filename, voice_dir=None):
        """Assets-root-relative path for a clip named in an event's voice
        manifest. None passthrough for null clips (a banner that continues
        the previous clip carries clip: null by design)."""
        if not filename:
            return None
        base = Path(voice_dir) if voice_dir else (
            Path(VOICE_DIR_NAME) / str(event_id))
        return str(base / str(filename))

    def voice_one_shot(self, event_id, key, voice_dir=None):
        """Assets-relative path for a TRIGGER-BOUND clip named in the event's
        voice manifest `one_shots` section (NVHA, 2026-08-06):

            "one_shots": {"accident": {"clip": "MAYDAY.wav", "trigger": "..."}}

        Returns None when there is no manifest, no such key, or no clip —
        callers then stay silent, so an event without one_shots behaves
        exactly as before. `trigger` is documentation for the human; the
        firing condition lives in the handler that owns that moment.

        Shape-tolerant on purpose: the manifests are hand-authored outside
        the repo, and the callers run inside handler __init__, which the
        runner does NOT wrap in try/except — a manifest written with
        `one_shots` as a LIST (the shape its sibling `banners` uses) must
        degrade to silence, not abort the session mid-study."""
        man = self.voice_manifest(event_id, voice_dir)
        section = (man or {}).get("one_shots")
        if not isinstance(section, dict):
            if section is not None:
                self._warn_once(
                    f"{event_id}:one_shots-shape",
                    f"{event_id}: manifest 'one_shots' is "
                    f"{type(section).__name__}, expected an object keyed by "
                    f"trigger name; ignoring it (silent)")
            return None
        row = section.get(str(key))
        if not isinstance(row, dict):
            return None
        return self.voice_clip(event_id, row.get("clip"), voice_dir)

    def voice_manifest(self, event_id, voice_dir=None, warn_missing=False):
        """Parsed voice manifest for an event —
        assets/audio/voice/<event_id>/manifest.json, or
        <voice_dir>/manifest.json when the event YAML overrides the
        directory. Cached; returns the dict or None. Missing is a normal
        state for most events (only voiced ones ship a manifest), so the
        one-shot warning is opt-in via warn_missing."""
        base = Path(voice_dir) if voice_dir else (
            Path(VOICE_DIR_NAME) / str(event_id))
        if not base.is_absolute():
            base = ASSETS_ROOT / base
        path = base / "manifest.json"
        key = str(path)
        if key in self._manifests:
            return self._manifests[key]
        man = None
        if path.is_file():
            try:
                with open(path, "r", encoding="utf-8") as f:
                    man = json.load(f) or None
            except Exception as e:
                self._warn_once(key, f"voice manifest {path} failed to "
                                     f"parse ({e}); voice clips disabled "
                                     f"for {event_id}")
        elif warn_missing:
            self._warn_once(key, f"no voice manifest at {path}; "
                                 f"{event_id} plays silent")
        self._manifests[key] = man
        return man

    # ── playback API ─────────────────────────────────────────────────────

    def play(self, name, volume=1.0):
        """One-shot SFX on any free unreserved channel."""
        snd = self._sound(name)
        if snd is None:
            return
        try:
            chan = pygame.mixer.find_channel(True)
            chan.set_volume(max(0.0, min(1.0, volume)))
            chan.play(snd)
        except Exception:
            pass

    def voice(self, name, volume=1.0):
        """Spoken prompt on the dedicated voice channel (interrupts any
        previous line — prompts must never overlap). Ambience ducks until
        the line finishes (restored in update())."""
        snd = self._sound(name)
        if snd is None:
            return
        try:
            chan = pygame.mixer.Channel(CH_VOICE)
            chan.set_volume(max(0.0, min(1.0, volume)))
            chan.play(snd)
            self._voice_chan = chan
            self._set_ambience_volume(AMBIENCE_DUCKED)
            self._ducked = True
        except Exception:
            pass

    def ambience(self, name, fade_ms=DEFAULT_FADE_MS):
        """Loop an ambience bed, crossfading from whatever bed is playing.
        Same name twice is a no-op (weather code may call this per-frame)."""
        if name == self._amb_name:
            return
        snd = self._sound(name)
        if snd is None:
            return
        try:
            old = self._amb_active
            new = (CH_AMBIENCE_B if old == CH_AMBIENCE_A else CH_AMBIENCE_A)
            if old is not None:
                pygame.mixer.Channel(old).fadeout(int(fade_ms))
            chan = pygame.mixer.Channel(new)
            level = AMBIENCE_DUCKED if self._ducked else AMBIENCE_VOLUME
            chan.set_volume(level)
            chan.play(snd, loops=-1, fade_ms=int(fade_ms))
            self._amb_active = new
            self._amb_name = name
            print(f"[audio] ambience -> {name}")
        except Exception:
            pass

    def stop_ambience(self, fade_ms=DEFAULT_FADE_MS):
        try:
            if self._amb_active is not None:
                pygame.mixer.Channel(self._amb_active).fadeout(int(fade_ms))
            self._amb_active = None
            self._amb_name = None
        except Exception:
            pass

    def update(self):
        """Per-frame housekeeping: restore ambience once a voice line ends.
        Cheap; call from the runner's main loop."""
        if not self.ok or not self._ducked:
            return
        try:
            if self._voice_chan is None or not self._voice_chan.get_busy():
                self._set_ambience_volume(AMBIENCE_VOLUME)
                self._ducked = False
                self._voice_chan = None
        except Exception:
            self._ducked = False

    def _set_ambience_volume(self, level):
        if self._amb_active is None:
            return
        try:
            pygame.mixer.Channel(self._amb_active).set_volume(level)
        except Exception:
            pass

    def stop_all(self):
        """Silence everything (runner teardown). Engine channels included."""
        try:
            pygame.mixer.stop()
        except Exception:
            pass
        self._amb_active = None
        self._amb_name = None
        self._voice_chan = None
        self._ducked = False


_manager = _AudioManager()

# Module-level API (project style — mirrors the overlays' module functions).
init = _manager.init
play = _manager.play
voice = _manager.voice
ambience = _manager.ambience
stop_ambience = _manager.stop_ambience
update = _manager.update
stop_all = _manager.stop_all
duration = _manager.duration
voice_clip = _manager.voice_clip
voice_one_shot = _manager.voice_one_shot
voice_manifest = _manager.voice_manifest


def is_ok():
    return _manager.ok


def has(name):
    """True when `name` resolves to an existing asset AND the mixer is up —
    lets callers keep a synthesized fallback (e.g. nvha3's bang)."""
    return _manager.ok and _manager._resolve(name) is not None


def play_slot(event_yaml, slot, kind="sfx", default=None):
    """Play an event YAML `audio:` slot (e.g. 'on_event_start'). A populated
    slot wins; otherwise `default` (a registry name) plays; with neither this
    is a silent no-op so unpopulated YAMLs behave exactly as before. kind:
    'sfx' (one-shot channel) or 'voice' (voice channel + ambience duck)."""
    cfg = (event_yaml or {}).get("audio") or {}
    name = cfg.get(slot) or default
    if not name:
        return
    if kind == "voice":
        _manager.voice(name)
    else:
        _manager.play(name)
