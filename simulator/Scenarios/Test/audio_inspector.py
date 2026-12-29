"""
audio_inspector.py — analyze Test/car_audio/, sort real car-sound files into
ego-audio ROLES, and build Test/audio_manifest.json (role -> resolved .wav
path). Generates synthetic seamless gap-filler loops into Test/audio/synthetic/
for any role the real pack doesn't cover. Also exposes the shared loader the
preview script uses to normalize whatever gets played.

TEST-ONLY tooling for Test/nvha3_collision_preview.py. numpy + stdlib `wave`
only; scipy/soundfile are used ONLY as a fallback to read non-PCM .wav.

ROLES:
  engine_idle   (required)  low steady engine bed
  engine_mid    (optional)  steadier/higher fundamental than idle
  engine_high   (optional)  highest fundamental -> enables the rev crossfade
  tire_skid     (wanted)    sustained broadband skid noise
  brake_squeal  (wanted)    high-frequency squeal
  wind_loop     (optional)  low-passed noise bed

Run standalone to (re)build the manifest + print the analysis:
    python Test/audio_inspector.py            # analyze car_audio + write manifest
    python Test/audio_inspector.py --print    # just print the current manifest

The manifest is HUMAN-EDITABLE: point any role at a different car_audio/ file
(or null), then run the preview — it uses the manifest as-is and only rebuilds
if the file is missing. stdout prefix "[nvha3_audio]".
"""

import argparse
import json
import os
import wave
from pathlib import Path

THIS_DIR = Path(__file__).resolve().parent          # Scenarios/Test

# The real pack may sit in either of these (the human dropped it under audio/).
# Files are searched RECURSIVELY, so a nested pack subfolder is fine too.
_CAR_AUDIO_CANDIDATES = (THIS_DIR / "car_audio", THIS_DIR / "audio" / "car_audio")


def _resolve_car_audio_dir():
    for d in _CAR_AUDIO_CANDIDATES:
        try:
            if d.is_dir() and any(p.suffix.lower() == ".wav" for p in d.rglob("*")):
                return d
        except Exception:
            pass
    return _CAR_AUDIO_CANDIDATES[0]


CAR_AUDIO_DIR = _resolve_car_audio_dir()             # REAL pack (read-only)
SYNTH_DIR = THIS_DIR / "audio" / "synthetic"         # generated gap-fillers
MANIFEST_PATH = THIS_DIR / "audio_manifest.json"
TARGET_SR = 44100

ROLES = ("engine_idle", "engine_mid", "engine_high",
         "tire_skid", "brake_squeal", "wind_loop")
ENGINE_ROLES = ("engine_idle", "engine_mid", "engine_high")

# Deterministic seeds so regenerated synth loops are stable run-to-run.
_SYNTH_SEED = {"engine_idle": 11, "engine_mid": 12, "engine_high": 13,
               "tire_skid": 21, "brake_squeal": 31, "wind_loop": 41}
_SYNTH_FUND = {"engine_idle": 70.0, "engine_mid": 120.0, "engine_high": 180.0}


# ---------------------------------------------------------------------------
# WAV reading (stdlib PCM; soundfile/scipy fallback for non-PCM)
# ---------------------------------------------------------------------------
def read_wav_float(path):
    """Return (mono_float[-1,1], sr, channels, bits). Tries stdlib wave (PCM);
    falls back to soundfile / scipy.io.wavfile for non-PCM formats."""
    import numpy as np
    try:
        with wave.open(str(path), "rb") as w:
            sr, ch, sw = w.getframerate(), w.getnchannels(), w.getsampwidth()
            raw = w.readframes(w.getnframes())
        bits = sw * 8
        if sw == 1:                                 # 8-bit unsigned
            a = (np.frombuffer(raw, dtype=np.uint8).astype(np.float32) - 128.0) / 128.0
        elif sw == 2:                               # 16-bit signed
            a = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
        elif sw == 3:                               # 24-bit signed packed
            b = np.frombuffer(raw, dtype=np.uint8).reshape(-1, 3).astype(np.int32)
            v = b[:, 0] | (b[:, 1] << 8) | (b[:, 2] << 16)
            v = np.where(v >= (1 << 23), v - (1 << 24), v)
            a = v.astype(np.float32) / float(1 << 23)
        elif sw == 4:                               # 32-bit int
            a = np.frombuffer(raw, dtype=np.int32).astype(np.float32) / float(1 << 31)
        else:
            raise ValueError(f"unsupported sample width {sw} bytes")
        if ch > 1:
            a = a.reshape(-1, ch).mean(axis=1)
        return a.astype(np.float32), sr, ch, bits
    except Exception as e_wave:
        try:
            import soundfile as sf
            data, sr = sf.read(str(path), always_2d=True)
            return (data.mean(axis=1).astype("float32"), int(sr), data.shape[1], 32)
        except Exception:
            pass
        try:
            from scipy.io import wavfile
            sr, data = wavfile.read(str(path))
            data = data.astype("float32")
            ch = data.shape[1] if data.ndim > 1 else 1
            a = data.mean(axis=1) if data.ndim > 1 else data
            mx = max(1.0, float(np.max(np.abs(a))))
            return (a / mx, int(sr), ch, 32)
        except Exception:
            raise e_wave


# ---------------------------------------------------------------------------
# Shared normalize helpers (used by the preview's loader)
# ---------------------------------------------------------------------------
def resample_linear(a, sr_in, sr_out):
    import numpy as np
    if sr_in == sr_out or len(a) < 2:
        return a
    n_out = int(round(len(a) * sr_out / float(sr_in)))
    if n_out < 2:
        return a
    xi = np.linspace(0.0, len(a) - 1, n_out)
    return np.interp(xi, np.arange(len(a)), a).astype("float32")


def loop_crossfade(a, sr, fade_s=0.03):
    """Blend the tail into the head so a real clip loops without a click."""
    import numpy as np
    fade = min(int(sr * fade_s), len(a) // 4)
    if fade < 2:
        return a
    ramp = np.linspace(0.0, 1.0, fade)
    a = a.copy()
    head, tail = a[:fade].copy(), a[-fade:].copy()
    a[:fade] = tail * (1.0 - ramp) + head * ramp
    return a[:-fade]


def load_role_stereo_int16(path, target_sr=TARGET_SR):
    """Read a role wav and normalize to (n, 2) int16 @ target_sr with a loop
    crossfade — ready for pygame.sndarray.make_sound. Does NOT touch originals."""
    import numpy as np
    p = Path(path)
    if not p.is_absolute():
        p = THIS_DIR / p
    a, sr, _ch, _bits = read_wav_float(p)
    a = resample_linear(a, sr, target_sr)
    a = loop_crossfade(a, target_sr)
    i16 = (np.clip(a, -1.0, 1.0) * 32767.0).astype(np.int16)
    return np.ascontiguousarray(np.column_stack([i16, i16]))


# ---------------------------------------------------------------------------
# Per-file analysis
# ---------------------------------------------------------------------------
def analyze_file(path):
    import numpy as np
    a, sr, ch, bits = read_wav_float(path)
    n = len(a)
    dur = n / float(sr) if sr else 0.0
    try:
        rel = path.relative_to(THIS_DIR).as_posix()
    except Exception:
        rel = str(path)
    base = dict(name=path.name, relpath=rel, dur=dur, sr=sr, ch=ch, bits=bits)
    if n < 64 or sr <= 0:
        base.update(shape="?", centroid=0.0, flat=1.0, fund=0.0,
                    loop_clean=False, role="unknown")
        return base

    # RMS envelope -> steady vs one-shot/decaying
    win = max(1, int(sr * 0.05))
    nw = max(2, n // win)
    env = np.array([float(np.sqrt(np.mean(a[i * win:(i + 1) * win] ** 2) + 1e-12))
                    for i in range(nw)])
    peak = float(np.max(env))
    end_rms = float(np.mean(env[int(nw * 0.85):])) if nw > 1 else peak
    steady = peak > 1e-4 and end_rms > 0.4 * peak
    shape = "STEADY" if steady else "ONE-SHOT/decay"

    # Spectrum of a windowed chunk
    m = min(n, 1 << 16)
    seg = a[:m] * np.hanning(m)
    mag = np.abs(np.fft.rfft(seg))
    freqs = np.fft.rfftfreq(m, d=1.0 / sr)
    msum = float(np.sum(mag)) + 1e-9
    centroid = float(np.sum(freqs * mag) / msum)
    flat = float(np.exp(np.mean(np.log(mag + 1e-9))) / (np.mean(mag) + 1e-9))
    lo_band = (freqs >= 40) & (freqs <= 400)
    fund = float(freqs[lo_band][int(np.argmax(mag[lo_band]))]) if np.any(lo_band) else 0.0
    low_energy = float(np.sum(mag[freqs <= 400]) / msum)
    high_energy = float(np.sum(mag[freqs >= 1500]) / msum)
    # high-band peakiness: a sharp narrowband tone (brake squeal) has one bin far
    # above the high-band mean; broadband skid noise stays flat (low peakiness).
    hi_mask = freqs >= 1500
    if np.any(hi_mask):
        hi_peakiness = float(np.max(mag[hi_mask]) / (np.mean(mag[hi_mask]) + 1e-9))
    else:
        hi_peakiness = 0.0

    # Filename keywords are the most reliable signal for descriptively-named real
    # packs (e.g. Freesound) — use them first, then fall back to the spectral
    # guess. "other" = accessory sounds (doors/wipers/ignition) that must NOT
    # fill a driving role.
    name = path.name.lower()

    def _has(*kw):
        return any(k in name for k in kw)

    if _has("brake", "squeal"):
        role = "brake"
    elif _has("wind", "window"):
        role = "wind"
    elif _has("skid", "snow", "frost", "gravel", "dirt", "field"):
        role = "skid"
    elif _has("door", "boot", "wiper", "ignition", "key", "gasoline", "fill"):
        role = "other"
    elif _has("engine", "idle", "cruis", "causeway", "driving", "drive",
              "starting", "auto-", "passing", "driveby", "fiat", "rapid",
              "speedy", "fast-"):
        role = "engine"
    elif fund > 0 and low_energy > 0.30 and centroid < 900:
        role = "engine"
    elif hi_peakiness > 20.0 and centroid > 1500:
        role = "brake"                       # strong narrowband high squeal
    elif flat > 0.20:
        role = "wind" if centroid < 700 else "skid"
    elif high_energy > 0.45 and centroid > 1600:
        role = "brake"
    elif centroid < 900:
        role = "engine"
    elif centroid > 1800:
        role = "brake"
    else:
        role = "skid"

    # Loop cleanliness (start vs end discontinuity, relative to RMS)
    rms = float(np.sqrt(np.mean(a ** 2) + 1e-12))
    disc = abs(float(a[0] - a[-1]))
    loop_clean = steady and disc < 0.15 * max(rms, 1e-3)

    base.update(shape=shape, centroid=centroid, flat=flat, fund=fund,
                loop_clean=loop_clean, role=role)
    return base


def _fmt_row(r):
    return (f"[nvha3_audio] {r['name'][:26]:26s} {r['dur']:5.1f}s {r['sr']:6d}Hz "
            f"{r['ch']}ch {r['bits']:2d}b {r['shape']:14s} "
            f"cen={r['centroid']:6.0f}Hz flat={r['flat']:.2f} "
            f"fund={r['fund']:5.0f}Hz loop={'clean' if r['loop_clean'] else 'click'}"
            f"  => GUESS:{r['role'].upper()}")


def assign_roles(analyses):
    """Map ROLES -> best car_audio path (relative to Test/), or None. Engine
    files: prefer STEADY (loopable beds), ordered by ascending fundamental ->
    idle/mid/high. Noise roles: prefer STEADY, then longest."""
    engines = [r for r in analyses if r["role"] == "engine"]
    # Prefer STEADY (loopable) beds; pad up to 3 with the LONGEST remaining
    # driving clips so the rev crossfade uses REAL audio rather than synthetic.
    steady = sorted([r for r in engines if r["shape"] == "STEADY"],
                    key=lambda r: r["fund"])
    others = sorted([r for r in engines if r["shape"] != "STEADY"],
                    key=lambda r: -r["dur"])
    pool = (steady + others)[:3]
    pool = sorted(pool, key=lambda r: r["fund"])     # order idle<mid<high by tone

    def best(cat):
        cands = [r for r in analyses if r["role"] == cat]
        if not cands:
            return None
        cands.sort(key=lambda r: (0 if r["shape"] == "STEADY" else 1, -r["dur"]))
        return cands[0]["relpath"]

    roles = {role: None for role in ROLES}
    for role, r in zip(ENGINE_ROLES, pool):          # up to 3 engines
        roles[role] = r["relpath"]
    roles["tire_skid"] = best("skid")
    roles["brake_squeal"] = best("brake")
    roles["wind_loop"] = best("wind")
    return roles


# ---------------------------------------------------------------------------
# Synthetic gap-fillers (only for null roles)
# ---------------------------------------------------------------------------
def _bin_freq(f, n, sr):
    k = max(1, int(round(f * n / sr)))
    return k * sr / float(n)


def _seamless_noise(n, rng, sr, lo=None, hi=None):
    import numpy as np
    nf = n // 2 + 1
    freqs = np.fft.rfftfreq(n, d=1.0 / sr)
    mag = np.ones(nf)
    if lo is not None:
        mag = mag * (freqs >= lo)
    if hi is not None:
        mag = mag * (freqs <= hi)
    sig = np.fft.irfft(mag * np.exp(1j * rng.uniform(0.0, 2.0 * np.pi, nf)), n=n)
    mx = float(np.max(np.abs(sig)))
    return sig / mx if mx > 0 else sig


def _write_wav_stereo(path, mono, sr):
    import numpy as np
    i16 = (np.clip(mono, -1.0, 1.0) * 32767.0).astype(np.int16)
    st = np.ascontiguousarray(np.column_stack([i16, i16]))
    with wave.open(str(path), "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(sr)
        w.writeframes(st.tobytes())


def generate_synth(role):
    """Generate a seamless synthetic loop for `role` into SYNTH_DIR; return its
    path relative to Test/ (or None on failure)."""
    try:
        import numpy as np
    except Exception as e:
        print(f"[nvha3_audio] numpy unavailable ({e}); cannot synth '{role}'.")
        return None
    SYNTH_DIR.mkdir(parents=True, exist_ok=True)
    sr = TARGET_SR
    rng = np.random.RandomState(_SYNTH_SEED.get(role, 7))
    if role.startswith("engine"):
        n = int(sr * 1.5)
        t = np.arange(n) / sr
        f0 = _bin_freq(_SYNTH_FUND.get(role, 90.0), n, sr)
        sig = (0.60 * np.sin(2 * np.pi * f0 * t)
               + 0.28 * np.sin(2 * np.pi * 2 * f0 * t)
               + 0.14 * np.sin(2 * np.pi * 3 * f0 * t)
               + 0.07 * np.sin(2 * np.pi * 4 * f0 * t))
        sig += 0.06 * np.sign(np.sin(2 * np.pi * f0 * t))
        sig *= 1.0 + 0.15 * np.sin(2 * np.pi * _bin_freq(4.0, n, sr) * t)
        sig = sig / np.max(np.abs(sig)) * 0.85
    elif role == "brake_squeal":
        n = int(sr * 1.0)
        t = np.arange(n) / sr
        f1 = _bin_freq(3100.0, n, sr)
        sig = 0.50 * np.sin(2 * np.pi * f1 * t) + 0.22 * np.sin(2 * np.pi * 2 * f1 * t)
        sig *= 1.0 + 0.30 * np.sin(2 * np.pi * _bin_freq(7.0, n, sr) * t)
        sig = sig * 0.7 + _seamless_noise(n, rng, sr, lo=2000.0) * 0.18
        sig = sig / np.max(np.abs(sig)) * 0.70
    elif role == "tire_skid":
        n = int(sr * 1.0)
        sig = _seamless_noise(n, rng, sr, lo=300.0, hi=6500.0) * 0.85
    else:  # wind_loop
        n = int(sr * 1.5)
        sig = _seamless_noise(n, rng, sr, hi=420.0) * 0.80
    fname = f"{role}_synth.wav"
    _write_wav_stereo(SYNTH_DIR / fname, sig, sr)
    print(f"[nvha3_audio] synthesized gap-filler {fname}")
    return f"audio/synthetic/{fname}"


# ---------------------------------------------------------------------------
# Manifest build / ensure
# ---------------------------------------------------------------------------
def _atomic_write_json(path, obj):
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(obj, f, indent=2)
    os.replace(tmp, path)


def build_manifest(verbose=True):
    files = (sorted([p for p in CAR_AUDIO_DIR.rglob("*")
                     if p.suffix.lower() == ".wav"])
             if CAR_AUDIO_DIR.is_dir() else [])
    if verbose:
        print(f"[nvha3_audio] analyzing {len(files)} .wav file(s) under {CAR_AUDIO_DIR}")
        if not files:
            checked = ", ".join(str(d) for d in _CAR_AUDIO_CANDIDATES)
            print(f"[nvha3_audio] NO .wav found — checked: {checked} (recursively)."
                  f" Drop the pack in one of those; until then all roles fall "
                  f"back to synthetic.")
    analyses = []
    for p in files:
        try:
            r = analyze_file(p)
            analyses.append(r)
            if verbose:
                print(_fmt_row(r))
        except Exception as e:
            print(f"[nvha3_audio] {p.name}: analysis failed ({e}); skipped")

    picked = assign_roles(analyses)
    roles = {role: picked.get(role) for role in ROLES}   # rel paths or None

    # Synthetic gap-fill for any role the real pack didn't cover.
    for role in ROLES:
        if roles[role] is None:
            roles[role] = generate_synth(role)

    manifest = {
        "_comment": ("role -> .wav path relative to Test/. HUMAN-EDITABLE: point "
                     "a role at a different car_audio/ file or set null to "
                     "silence it. The preview uses this as-is; DELETE this file "
                     "(or run audio_inspector.py) to rebuild from car_audio/."),
        "_roles": {
            "engine_idle": "required low engine bed",
            "engine_mid": "optional mid-rev engine (higher fundamental)",
            "engine_high": "optional high-rev engine (enables the rev crossfade)",
            "tire_skid": "sustained skid noise",
            "brake_squeal": "high-frequency brake squeal",
            "wind_loop": "low-passed wind bed",
        },
        "target_sr": TARGET_SR,
        "roles": roles,
    }
    _atomic_write_json(MANIFEST_PATH, manifest)
    if verbose:
        print("[nvha3_audio] final role -> file manifest:")
        for role in ROLES:
            val = roles[role]
            tag = ("synthetic" if val and "synthetic" in val
                   else ("real" if val else "SILENT"))
            print(f"[nvha3_audio]   {role:13s} -> {val}  [{tag}]")
        print(f"[nvha3_audio] wrote {MANIFEST_PATH}")
    return manifest


def ensure_manifest(verbose=False):
    """Return the manifest dict. Respects an existing manifest (human edits);
    only (re)builds when it's missing/unreadable."""
    if MANIFEST_PATH.is_file():
        try:
            m = json.load(open(MANIFEST_PATH, encoding="utf-8"))
            if verbose:
                print(f"[nvha3_audio] using existing manifest {MANIFEST_PATH} "
                      f"(edit it to override picks; delete it to rebuild)")
            return m
        except Exception as e:
            print(f"[nvha3_audio] manifest unreadable ({e}); rebuilding")
    return build_manifest(verbose=True)


def main():
    p = argparse.ArgumentParser(description="Analyze car_audio/ + build the "
                                            "ego-audio role manifest.")
    p.add_argument("--print", action="store_true", dest="print_only",
                   help="just print the current manifest (no rebuild)")
    args = p.parse_args()
    if args.print_only:
        if MANIFEST_PATH.is_file():
            m = json.load(open(MANIFEST_PATH, encoding="utf-8"))
            print(json.dumps(m, indent=2))
        else:
            print(f"[nvha3_audio] no manifest at {MANIFEST_PATH}; run without "
                  f"--print to build it.")
        return
    build_manifest(verbose=True)        # standalone run always (re)builds


if __name__ == "__main__":
    main()
