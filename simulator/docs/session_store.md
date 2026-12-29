# Session Store — the contract between prepare_session and the review viewer

Store version: **1** (`store_version` in meta.json). The viewer declares which
versions it reads and hard-refuses others. Any breaking change to file names,
column names, mask polarity, or response shapes bumps this number; additive
changes (new columns, new signals, new derived entries, new label sources) do
NOT.

Owner of this document and everything it describes:
`sensor_receiving_wsl/postprocessing/edd_store/` (data-processing side).
The viewer consumes; it never computes physiology and never parses mcap
except byte-range reads driven by the frame index.

---

## 1 · Directory layout

```
<data_root>\data_check\<session>\<bag_folder_name>\
    meta.json
    signals\<id>.parquet              one per signal stream
    signals\<id>_gaps.parquet         only where transport loss exists (ecg, emg)
    derived\<id>.<name>.parquet       precomputed defaults
    labels.parquet
    frames_color.parquet
    frames_ir.parquet
```

- `<bag_folder_name>` mirrors the raw bag folder name verbatim — even where
  the name is wrong (a mislabelled quadrant is corrected in meta.json, never
  by renaming). Filenames are opaque; NOTHING is ever inferred from them.
- Production data root: `…\Emotion Detection\` (parallel to edd-clean), i.e.
  `…\Emotion Detection\data_check\…`. Development root (sandbox):
  `edd-clean/data/data_check/`. Identical shape.
- Raw bags are read-only. The only file ever added to a raw session folder is
  `session_config.yaml` (below).

## 2 · session_config.yaml (at raw session root, human-written)

```yaml
session: Ignacio_PilotTest_1
participant: Ignacio
date: 2026-08-07
bags:
  Ignacio_PilotTest_1_PVHA_20260807_112102:   # folder name (local copy renamed)
    quadrant: PVHA
    note: "recorded under the name BASELINE; renamed on laptop copy only"
  Ignacio_PilotTest_1_NVHA_20260807_122211:
    quadrant: NVHA
  Ignacio_PilotTest_1_NVLA_20260807_124158:
    quadrant: NVLA
    aborted: true
    note: "false start, 15 s"
  Ignacio_PilotTest_1_NVLA_20260807_124244:
    quadrant: NVLA
  Ignacio_PilotTest_1_PVLA_20260807_115550:
    quadrant: PVLA
```

`prepare_session.py` refuses to build a bag with no entry here (quadrant truth
must be explicit, never guessed).

## 3 · meta.json

```json
{
  "store_version": 1,
  "session": "Ignacio_PilotTest_1",
  "participant": "Ignacio",
  "quadrant": "PVHA",
  "quadrant_source": "session_config.yaml",
  "aborted": false,
  "note": "recorded under the name BASELINE; renamed on laptop copy only",
  "bag": {
    "file": "Ignacio_PilotTest_1_PVHA_20260807_112102_0.mcap",
    "path_abs": "C:\\...\\data\\pilot1\\Ignacio_PilotTest_1_PVHA_20260807_112102\\...mcap",
    "size_bytes": 7740004921,
    "checksum": "…hex…",
    "checksum_scheme": "sha256:head1m+tail1m+size",
    "chunk_compression": "none"
  },
  "t0_unix_ns": 1786094462624888048,
  "duration_s": 2084.1,
  "signals": [
    {
      "id": "ecg",
      "file": "signals/ecg.parquet",
      "label": "Shimmer ECG",
      "kind": "timeseries",
      "unit": "mV",
      "rate_hz_nominal": 256,
      "channels": ["la_ra", "ll_ra", "vx_rl"],
      "mask_columns": ["mask_leadoff"],
      "gaps_file": "signals/ecg_gaps.parquet",
      "quality_companion": null,
      "derived_defaults": ["ecg.beats", "ecg.hr"],
      "qc": {
        "rows": 409821,
        "rate_hz_effective": 196.6,
        "loss_pct": 21.5,
        "anchor_offset_s": 0.052,
        "anchor_residual_p50_ms": 97.5,
        "bag_count_match": true
      }
    }
  ],
  "labels_file": "labels.parquet",
  "frame_index": { "color": "frames_color.parquet", "ir": "frames_ir.parquet" },
  "derive_versions": { "ecg.beats": "0.1", "eda.scl": "0.1" },
  "tool_git_sha": "…",
  "built_at": "2026-08-12T…",
  "build_host": "sandbox|laptop"
}
```

Checksum: sha256 over (first 1 MiB ‖ last 1 MiB ‖ `str(size_bytes)`).
`chunk_compression` is `"none"` only if EVERY chunk record agrees; otherwise
the literal set found (e.g. `"mixed:none+zstd"`). Viewer hard-refuses ≠ "none"
and any name/size/checksum mismatch — loud error, no frame serving.

## 4 · Timebase (column `t`, seconds from `t0_unix_ns`)

`t` is CANONICAL. Never log_time, never index/rate. Per stream:

| Stream | `t` construction |
|---|---|
| ecg, eda, emg | 24-bit `device_ts_raw` unwrapped (Δ<0 → +2²⁴), ÷32768 → device s; anchored: `t = τ + P₂(host_ts − τ)` |
| eeg, eeg_quality | `lsl_timestamp` anchored the same way (P₂ of `log_time − lsl`) |
| tobii | receiver's `header_stamp` (already device-anchored ROS time) − t0 |
| ear_mar | `header_stamp` − t0 |
| audio_db | log_time − t0 (1 value/s; batching irrelevant) |
| vehicle_status, vehicle_control | payload timestamp if present, else log_time − t0 |
| labels | log_time − t0 |
| frames | RealSense per-frame metadata sensor timestamp, anchored; fallback header_stamp |

Every signal parquet also carries `t_host` and/or `t_log` (whichever exist)
for auditing. Anchor offset and residual distribution are in meta.json `qc`.

## 5 · Signal parquets

Common rules:
- Column `t` (float64 s) first; then `t_host`/`t_log`; then channels
  (float; NaN = value not usable); then `mask_*` columns.
- **Masks: prefix `mask_`, dtype uint8, `1 = exclude.`** Discoverable via
  `mask_columns` in meta. One windowed read returns values + trust together.
- Sentinels are GONE at store level: anything the sender used as a sentinel
  (−1000 kΩ, −1 µS, 0.0 mm diameter, 32768 raw) is already NaN in the value
  column, with the reason in a mask column.

Per-signal schemas (channels abbreviated):

| id | channels | masks | notes |
|---|---|---|---|
| ecg | la_ra, ll_ra, vx_rl (mV) | mask_leadoff (any electrode off, from exg status bits; per-electrode booleans lo_ll, lo_la, lo_ra, lo_rld, lo_vx also included) | gaps file |
| eda | gsr_usiemens, gsr_kohm, gsr_raw, gsr_range | mask_invalid (sentinel/pole/out-of-spec), mask_settling (80 ms post range switch), mask_artifact (|Δ|>0.05 µS/sample) | |
| emg | ch1, ch2 (mV) | mask_artifact (sustained-contact rule) | gaps file |
| eeg | 32 electrode columns (µV), counter, interpolate | mask_counter_skip | quality_companion: eeg_quality |
| eeg_quality | 32 quality columns (0–4), overall, battery_pct, sample_rate_quality | — | 2 Hz |
| tobii | diam_l, diam_r (mm), gaze display/ucs/origin xyz per eye | mask_invalid_l, mask_invalid_r, mask_speed_l, mask_speed_r (Kret & Sjak-Shie median+16·MAD) | diameters NaN where invalid |
| ear_mar | ear, perclos, blink_freq, face_detected | — | scales unverified (flag in label) |
| audio_db | db, threshold | — | 10 Hz |
| luminance | luminance (0–255) | — | ~2 Hz, mean greyscale of the driver-view JPEG, precomputed at build time (decoding on demand is far too slow to scrub); exists to expose the pupil/light-reflex confound |
| vehicle_status / vehicle_control | scalar payload fields flattened | — | |

`signals/<id>_gaps.parquet` — one row per transport gap (device-counter
discontinuity ≥ 2 sample periods). Pinned dtypes:

| column | dtype | meaning |
|---|---|---|
| t_start | float64 | canonical t of the last sample BEFORE the gap |
| duration_s | float64 | (n_missing) × nominal period |
| n_missing | int64 | samples the device produced that never arrived |

**Viewer-owned files:** the viewer writes `review_comments.jsonl` (rows keyed
by bag checksum) into the store folder. `prepare_session` NEVER deletes or
overwrites any file it did not create: rebuilds write only the §1-listed
names, and refuse (with a clear error) rather than clobber an unknown file
that collides with a §1 name.

## 6 · labels.parquet

All label sources verbatim, unfiltered, union of columns, nulls where absent:

| column | notes |
|---|---|
| t | canonical |
| source | `self_report` \| `observer` \| `comment` (future additive: `segment`) |
| section_id | self_report |
| valence, arousal, dominance | self_report and observer, in the scale named by `scale`: `"vad[-1,1]"` (continuous, 2 dp, neutral 0.00; bags from 2026-10-23 on) or absent/null = the 1–9 SAM grid (pilot bags). Never converted by the store; reference map `new = (old − 5) / 4` |
| scale | self_report and observer (2026-10-23 on); null on pilot bags |
| quadrant, carried_forward, valence_changed, arousal_changed, dominance_changed | self_report (2026-10-23 on, verbatim pass-through): carry-forward scope, whether the sliders started at the previous report of that quadrant, and whether the participant moved each slider — `*_changed = false` with `carried_forward = true` is an untouched carry-forward |
| picture_mode, opened_at_t, closed_at_t | self_report (times converted to bag-relative s) |
| observer_id | observer, comment |
| drowsiness_level, distracted | observer |
| text | comment |
| submit_type | **reserved canonical column** — null on bags recorded before the annotation side ships submission flags; once shipped, the store normalises whatever the raw field is called into this column (lowercased), keeping the raw column alongside. Consumers key on `submit_type`, never on the raw name |

Labels may gain further columns additively (verbatim pass-through of new
message fields); unknown columns never break store_version 1. The observer
stream is a periodic state broadcast (sticky auto-flush per 60 s window +
client safety-net), NOT an event series — use the derived
`labels.observer_changes` for human-action events; its
`stats.flags.submit_flags_present` says whether the bag carries real flags
or the change-collapse fallback is in effect.

## 7 · derived/ — precomputed defaults

| file | shape |
|---|---|
| derived/eda.scl.parquet | t, scl_filtfilt, scl_iir (full rate) — minimap source |
| derived/eda.scr_events.parquet | t_onset, amplitude_us, rise_s, plausible |
| derived/ecg.beats.parquet | t_peak, rr_prev_s, accepted, reject_reason, hole_spanned |
| derived/ecg.hr.parquet | t, hr_bpm (accepted beats, 11-beat rolling median) |
| derived/emg.envelope.parquet | t, env_ch1, env_ch2 (100 ms RMS), n_valid_frac |
| derived/emg.artifact_segments.parquet | t_start, t_end, channel |
| derived/tobii.blinks.parquet | t_start, duration_s, type (blink\|gaze_lost) |
| derived/tobii.pupil_clean.parquet | t, diam_mm (masked, ≤500 ms interp) |
| derived/eeg.bandpower.parquet | t (4 s grid), <ch>_<band> log10 µV²/Hz, mask_motion, quality snapshot |

Every derived parquet's sidecar QC (n_used, n_rejected, params) is embedded
in parquet file metadata AND repeated in meta.json `derive_versions`.

## 8 · Derived-computation registry (on-demand compute)

Plain-Python package, importable without ROS:
`from edd_store import derive` (viewer calls in-process).

Descriptor (what the viewer builds menus from — `derive.catalog()`):

```json
{
  "id": "ecg.hr",
  "label": "Heart rate",
  "requires": ["ecg"],
  "params": [{"name": "smooth_beats", "type": "int", "min": 1, "max": 31,
              "step": 2, "default": 11, "unit": "beats"}],
  "output": "timeseries",
  "window": {"min_s": 10.0, "max_s": null},
  "precomputed": true,
  "derive_version": "0.1"
}
```

`output` kinds and their response payloads
(`derive.run(id, store_path, t0, t1, params) →` dict):

| kind | payload |
|---|---|
| timeseries | `{"t": […], "series": {name: […]}, "masks": {name: […]}}`; may add `markers` (dict of name → list of t) and `spans` |
| event_series | `{"events": [{"t": …, fields…}]}` |
| heatmap | `{"t": […], "channels": […], "z": [[…]], "z_unit": "…"}` |
| bundle | a composite payload (see `eeg.analyse`) carrying `psd`, `spectrogram`, `band_power`, `positions`, `indices`, `quality`, `caveats` |
| scatter | `{"x": […], "y": […], "labels": {...}}` |
| scalar_block | `{"stats": {name: value}}` (window summary numbers) |

EVERY response additionally carries:
`{"stats": {"n_used": …, "n_rejected": …, "flags": {…}},
  "params_used": {…}, "derive_version": "…"}`.

Failures are returned, not raised: `{"error": "...", "detail": "...",
"derive_version": "..."}` — e.g. `baseline_required`, `baseline_empty`,
`baseline_too_few_beats`, `signal_missing`, `window_too_short`. The viewer
should surface `detail` verbatim.

### Baseline convention

Metrics whose descriptor sets `"needs_baseline": true` gain a parameter
`{"name": "baseline", "type": "region", "default": null}`. The viewer passes
`"baseline": [t0, t1]` — the region the user saved — and `run()` slices the
same signals to it automatically. Without it the call returns
`baseline_required` rather than silently guessing a reference.

Responses from baseline metrics also carry `baseline_value`,
`baseline_unit` and a count (`baseline_n_samples` / `baseline_n_beats`) so
the UI can print the reference numerically beside the plot.

**The saved baseline is viewer-owned state**, written as `baseline.json` in
the store folder keyed by bag checksum. Like `review_comments.jsonl`,
`prepare_session` never touches it.

### Descriptor fields the UI uses

`overlay_on_raw` (can be drawn on top of the raw trace), `always_show`
(render without being selected — used by `eeg.quality`),
`on_demand_button` (render as a button with this label instead of computing
on scroll — used by `eeg.analyse`). Parameter types: `int`, `float`, `bool`,
`choice` (+`choices`), `multichoice` (+`choices`), `region`.

Environment: laptop venv is Python 3.12 / numpy 2.4 / pandas 3.0; repo code
stays 3.10-syntax. numpy-2- and pandas-3-safe idioms mandatory. Regression
fixtures (pilot bags) are the test suite.

## 9 · Frame index

`frames_color.parquet` / `frames_ir.parquet`, one row per CAPTURED frame
(union of image messages and RealSense metadata messages, matched by driver
stamp within ± half frame period):

| column | dtype | notes |
|---|---|---|
| t | float64 | capture time, anchored |
| t_log | float64 | receive time |
| frame_number | int64 | RealSense counter (from metadata; −1 if meta_present == 0) |
| image_present | uint8 | 0 ⇒ captured but not in bag (viewer counts, never skips silently) |
| meta_present | uint8 | metadata message existed |
| byte_offset | int64, **nullable** | **start of the JPEG payload bytes inside the mcap file**; null when image_present == 0 |
| byte_length | int64, **nullable** | JPEG byte count; null when image_present == 0. Serving is `seek(offset); read(length)` — no CDR parsing, no mcap library |

Valid only while chunks are uncompressed — enforced by §3's hard-refuse.
Bags stay uncompressed until viewer v1 ships (also noted in
sensor_data_reference.md; do not enable rosbag2 compression on the
workstation until then).

## 10 · Build-time validation (every run, `--strict` makes fatal)

1. Row counts per topic == metadata.yaml counts (lossless extraction).
2. `t` strictly monotonic per signal; anchor residuals ≥ −5 ms, p50 recorded.
3. Mask fractions within sane bounds; NaN only where a mask explains it.
4. Frame index: Σ image_present == bag image-message count; offsets spot-read
   and verified to start with JPEG magic (0xFFD8) on a 1 % sample.
5. Derived spot-checks against pinned pilot values (regression fixtures).

QC report printed and saved as `build_report.txt` beside meta.json.
