# Sensor Data Reference — stream → log → bag → interface

**Purpose.** One place that records, for every sensor, exactly what the data
looks like at each stage: how it is produced, how it travels, what gets written
into the MCAP bag, and what the interface shows live. Built so that after the
first full dry run we can come back here and change the bagging/streaming
decisions with the evidence in front of us instead of guessing.

**How to use it.** Each sensor has the same six-part section. Fill it in as we
walk the sensors one at a time. Anything not yet verified against real data is
marked `[UNVERIFIED]`. After the dry run, work through
[§Dry-run checklist](#dry-run-checklist) and then
[§Post-dry-run decisions](#post-dry-run-decisions).

**Status:** Shimmer ECG, EDA, EMG, Emotiv EEG, Tobii eye tracking, Camera and
MediaPipe drowsiness closed. Remaining stubs: microphone/voice, CARLA telemetry,
labels.

**⚠ Three time-critical items** — all are code changes needed *before* the dry run,
because unlike a sampling rate or a threshold they cannot be fixed afterwards:

1. **Gaze is discarded.** Eye tracking throws away gaze position, gaze origin and
   both hardware timestamps — [Eye tracking](#eye-tracking--tobii) §4. Gaze not
   recorded cannot be reconstructed.
2. **Video has no frame timestamps.** `/camera/sync` is declared, bagged, and never
   published, so the MP4s cannot be aligned to anything —
   [Camera](#camera--realsense-rgb--depth--ir) §6.
3. **IR has no redundant copy.** Only `<bag>_ir.mp4` exists, in the format the owner
   specifically distrusts, with no frame index —
   [Camera](#camera--realsense-rgb--depth--ir) §3.

**Size reality check.** Video is roughly **95% of the dataset** (~7–8 GB per bag,
~35–40 GB per participant). All the physiological topics combined are well under 1 GB
per bag. Optimising Shimmer payloads is worth doing because they are pure waste, but
it is not what fills the disk.

**Cross-sensor decision — EXG status word.** Read and bag `exg1_status` /
`exg2_status` on **every** Shimmer product where the API exposes it (ECG, EMG; EDA
uses the GSR path and has no EXG status). Done for both: ECG and (as of
2026-08-18) EMG read the word **and** enable the lead-off comparators — the bits
are disabled by Shimmer's own recommended register config and undocumented by
Shimmer, so both deviate deliberately; see [Shimmer EMG](#shimmer-emg) for the
register detail. The EMG bit map is still `[UNVERIFIED]` pending a bench test.

**Do not** delete the `[UNVERIFIED]` markers without actually verifying — they
are the record of what we know versus what we assumed.

---

## Contents

- [Shared architecture](#shared-architecture)
- [What a recording produces on disk](#what-a-recording-produces-on-disk)
- [The three clocks](#the-three-clocks)
- [Synchronisation strategy](#synchronisation-strategy)
- [Per-sensor sections](#per-sensor-sections)
  - [Shimmer ECG](#shimmer-ecg) — closed
  - [Shimmer EDA](#shimmer-eda) — closed
  - [Shimmer EMG](#shimmer-emg) — closed
  - [Emotiv EEG (Flex / EPOC X)](#emotiv-eeg-flex--epoc-x) — closed
  - [Camera — RealSense RGB / Depth / IR](#camera--realsense-rgb--depth--ir) — closed
  - [Eye tracking — Tobii](#eye-tracking--tobii) — closed
  - [Voice — Rode mic](#voice--rode-mic) — stub
  - [Drowsiness metrics — MediaPipe](#drowsiness-metrics--mediapipe) — closed (see Camera §8)
  - [CARLA vehicle telemetry](#carla-vehicle-telemetry) — stub
  - [Labels — self-report and observer annotation](#labels--self-report-and-observer-annotation) — stub
- [Cross-cutting issues found](#cross-cutting-issues-found)
- [Dry-run checklist](#dry-run-checklist)
- [Post-dry-run decisions](#post-dry-run-decisions)

---

## Shared architecture

Two families of sensor, and the difference matters for every decision below.

**Windows-tethered sensors** (Shimmer ECG/EDA/EMG, Emotiv EEG). The vendor API
is Windows-only — Shimmer via the C# `ShimmerAPI` over a serial COM port,
Emotiv via EmotivPRO's LSL outlets. A Windows sender program reads the device,
writes every packet as one line of JSON to a local file, and pushes the same
line over TCP to a receiver node on the Linux side. The receiver parses each
line only to check it is valid JSON, then republishes it as `std_msgs/String`
with the JSON text in `msg.data`. Nothing on the Linux side interprets the
contents.

**Linux-native sensors** (RealSense camera, Rode mic, Tobii, CARLA). Driver runs
directly on Linux and publishes typed ROS messages. No TCP hop, no JSON.

Consequences of the Windows-tethered path, which apply to every sensor in that
family: an extra clock to reconcile, an extra place data can be silently lost,
and a bag that stores numbers as text rather than binary.

```
Windows-tethered:
  device --(serial/BLE or LSL)--> Windows sender --(TCP, JSONL)--> Linux receiver node
        --> /topic  (std_msgs/String, JSON in .data)  --> ros2 bag record --> MCAP
        \--> also written to a local .jsonl backup file on Windows

Linux-native:
  device --(USB)--> ROS driver node --> /topic (typed msg) --> ros2 bag record --> MCAP
```

The interface (`emotion_web_interface`, Flask on :5000) sits alongside as
`SensorMonitorNode`: it subscribes to the same topics for live display, and
shells out to `ros2 bag record` for the actual recording. It is not in the
recording path for physiological data — if the interface crashes, the bag
process keeps going, and vice versa.

---

## What a recording produces on disk

Session directory, from `core/recorder.py` + `config.py`:

```
<repo>/data/bags/<PID>_<SID>_<scenario>_<YYYYmmdd_HHMMSS>/
  ├── metadata.yaml          ← written by ros2 bag on stop
  └── *.mcap                 ← all BAG_TOPICS
<repo>/data/bags/<same>_video.mp4    ← RGB 848x480, mp4v, FPS measured from first 30 frames
<repo>/data/bags/<same>_ir.mp4       ← IR 848x480
<repo>/data/bags/<same>_audio.wav    ← mono 16-bit 48 kHz
```

Note the sidecars sit **beside** the bag folder, not inside it. Video and IR
frames are **not** in the MCAP — only `/camera/sync` (frame number → ROS
timestamp) plus a compressed-colour topic. Any tool that reads the bag alone
cannot see the video.

**Segmentation (decided).** Each quadrant starts a new bag. One participant
produces **5 bags**: BASELINE + PVHA + PVLA + NVHA + NVLA. Export is therefore
per-bag / per-quadrant, never whole-study.

Approximate bag durations (derived from event YAML `duration_s`, `laps_required`,
route arc 1193.75 m/lap, and the configured target speeds — `[UNVERIFIED]`,
confirm against the dry run):

| Quadrant | Events | Driving time | + intros/questionnaires | Bag duration |
|---|---|---|---|---|
| BASELINE | 3 × `duration_s: 300` | 15 min | ~5 min | **~20 min** |
| PVHA | 6 events, 10 laps total | ~20 min | ~9 min | **~30 min** |
| PVLA | 10 min + lap + 10 min | ~25 min | ~6 min | **~30 min** |
| NVHA | 4 segments, 900 s timer | ~15 min | ~7 min | **~22 min** |
| NVLA | 2 × 900 s (production) | 30 min | ~4 min | **~34 min** |

So roughly **20–35 min per bag**, and about 2.5–3 h of recording per
participant across the five.

**Other files worth knowing about:**

- `metadata.yaml` — machine-generated by rosbag2 on clean shutdown. Holds
  storage id, duration, starting time, message count, per-topic message counts,
  QoS profiles, relative file paths, compression settings. **Do not hand-append
  to it**: rosbag2's own reader deserialises this file into a fixed struct and
  unknown keys may be rejected, and the file is rewritten wholesale when
  recording stops so anything added mid-session is lost. Newer rosbag2 has a
  `custom_data` map intended for exactly this purpose — `[UNVERIFIED]` whether
  the Humble build in use exposes it. Check before relying on it.
- `bag.log` — only produced by the standalone `--bag` mode inside
  `shimmer_*_pub.py`, **not** by the dashboard recorder. The dashboard's
  `ros2 bag record` subprocess gets `stdout=PIPE, stderr=PIPE` and nobody ever
  reads those pipes (see [Cross-cutting issues](#cross-cutting-issues-found)).
- Windows-side `.jsonl` backups — one per sender per run, e.g.
  `sensor_streaming_windows/Shimmer/ShimmerEcgTcp/out/shimmer_ecg_<ts>.jsonl`.
  These are the fallback if TCP silently dies, and the only copy of anything the
  bag missed. **They must be collected as part of the session data**, and they
  are currently not named after the participant or session.

---

## The three clocks

Every Windows-tethered sample carries timestamps from different clocks that
measure different things. Getting this right is what makes cross-sensor
alignment possible.

| Clock | Where from | What it is good for | What it cannot do |
|---|---|---|---|
| **Device** (`device_ts_ms`) | The sensor's own crystal | Spacing between samples — perfectly uniform | Tell you the time of day; it counts uptime since power-on |
| **Windows host** (`host_ts_ms`) | `DateTimeOffset.UtcNow` in the sender callback | Anchoring to wall clock / time of day | Give precise per-sample timing — it includes variable transport delay |
| **Bag time** | Linux, when the message was received | Coarse cross-topic ordering | Anything precise; adds TCP + ROS queueing on top |

**Measured on real Shimmer data** (`ShimmerEdaTcp/out/shimmer_eda_20260630_151511.jsonl`,
42,205 samples over 329.7 s at 128 Hz):

- `device_ts_ms` steps by **exactly 7.8125 ms every single time** — min, max and
  median identical. It is a sample counter converted to milliseconds, not a
  measurement. Perfect for signal timing; blind to transport jitter; a *dropped*
  sample still shows up as a doubled step, so it does detect losses.
- `device_ts_raw` **wraps** (24-bit counter at 32,768 Hz → every 512 s ≈ 8.5 min).
  Confirmed: one wrap in that file, `min=127 max=16777087`.
- `device_ts_ms` is **monotonic straight through the wrap** — 0 non-increasing
  steps in 42,204. ShimmerAPI unwraps the calibrated value for us.
  **`device_ts_ms` is safe to use as a timebase; `device_ts_raw` is not.**
- Device clock runs **~42 ppm fast** vs Windows (device reported 13.75 ms more
  elapsed time over 329.7 s). Over a 30 min bag that is **~75 ms**; over a 3 h
  session, ~450 ms.
- `host_ts_ms` arrives **in bursts**: median gap 7 ms as expected, but 379 stalls
  over 50 ms (worst 105 ms), and 1% of samples sharing the same millisecond.
- Fitting a straight line from device time to host time leaves residual scatter
  of **13 ms standard deviation, 30 ms at the 95th percentile, 95 ms worst case**.

**The rule that follows.** Use `device_ts_ms` for anything *within* one sensor's
signal. Use a fitted device→host line (slope *and* offset, estimated across the
whole bag — not a single offset taken at the start) to place that sensor on the
wall clock. Record the fit residual per bag: **that residual is the honest
statement of cross-sensor alignment precision**, and it is roughly ±30 ms for
Shimmer. Sub-second alignment is solid. Frame-accurate alignment to 60 fps video
(17 ms/frame) is not achievable from these timestamps.

Also: Windows and Linux must be NTP-synced to the same source, or an unknown
constant offset sits on top of all of the above.

---

## Synchronisation strategy

Two problems get conflated under the word "sync". They need different solutions
and only one of them is a measurement problem.

- **A. Common timeline** — putting every stream on one shared clock, so that
  `t = 412.3 s` means the same instant for ECG, EEG, video and telemetry. This is
  a measurement problem with a right answer and a quantifiable error.
- **B. Common grid** — sensors sample at different rates (256, 128, 60, 10 Hz,
  once per segment), so even on a perfect shared timeline their datapoints do not
  land at the same moments. This is a **design choice**, not a measurement, and it
  is made at analysis time — not at recording time.

### A. Common timeline

**Master clock: Linux ROS/system time** (the bag clock). It wins because every
message in the bag carries it, the Linux-native sensors stamp it at source, and
it is what the MCAP is indexed by.

| Sensor family | Native clock(s) | Mapping to master |
|---|---|---|
| Linux-native — camera, mic, Tobii, MediaPipe, CARLA | ROS time, stamped at source | Identity, plus a small roughly-constant driver/USB latency |
| Shimmer ECG / EDA / EMG | `device_ts_ms` (perfect spacing) + `host_ts_ms` (Windows wall clock) | Fit `device → host` line across the bag, then apply a measured `host → ROS` offset |
| Emotiv EEG Flex / EPOC | `lsl_timestamp` + `host_unix_ts` | Same shape as Shimmer |

**Do not use bag receive time as the per-sample clock for the Windows-tethered
sensors.** It is *worse* than `host_ts_ms`, for a specific reason. The receiver
loop is:

```python
while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.1)
    node.pump_tcp()          # conn.recv(65536)
```

With no timers or subscriptions to service, `spin_once` blocks for its full
0.1 s, so the loop turns over at roughly 10 Hz, and each `recv(65536)` pulls up
to ~190 ECG lines at once — all published back-to-back and all landing in the bag
with near-identical timestamps. So bag time clumps ~190 samples into one instant
and adds up to 100 ms of polling delay on top of the transport delay already
baked into `host_ts_ms`.

ROS time is still the right *reference frame*. It is just not the right
*per-sample stamp* for anything that arrived over TCP as JSON.

**Estimating the `host → ROS` offset with no extra hardware.** Windows and Linux
each have their own system clock. For every message:

```
bag_time = host_ts + clock_offset + transport_latency_i
```

`transport_latency_i` is always positive and variable, so
`min(bag_time − host_ts)` over a whole bag ≈ `clock_offset + best_case_latency`.
With ~460,000 ECG samples in a 30 min bag, plenty land on a lucky low-latency
pass, so the minimum is a stable estimate. It is biased high by the best-case
transport time (a few ms), which is small and consistent. This is the same
principle NTP uses, and it works on data already being recorded — no code change.
The implementation lives in `postprocessing/clock_alignment.py` (`align_to_ros()`).

**NTP synchronisation (now automated).** The lab network setup
(`tools/lab_network/setup_lab_network.sh`) configures the workstation as the NTP
server for the lab subnet via chrony, and advertises it to Windows machines via
DHCP option 42. The Shimmer `.bat` launchers explicitly point `w32tm` at the
workstation and log sync status to a file. The dashboard captures `chronyc
tracking` output at session start and stop (`*_clock_start.json` /
`*_clock_stop.json` alongside each bag), and warns the operator if the clock
offset exceeds 10 ms. See `docs/lab_network.md` §Time synchronisation for
setup details.

If the two machines are not synced, the offset between them can be seconds and
is **unrecoverable after the fact** — no post-processing brings it back.

**Verification: sync taps.** Everything above is computed and therefore assumed.
One physical action verifies it across every modality at once: at the start and
end of each bag, the participant gives the steering wheel **three firm taps**.
That single event appears simultaneously in:

- the microphone (audible knock),
- the RGB and IR video (visible arm motion),
- ECG and facial EMG (motion artefact burst),
- CARLA telemetry (steering/wheel input spike).

Aligning the streams on that shared spike gives an independent check on the
computed offsets, and if they disagree, the taps win. Costs about 10 seconds per
bag. This is standard practice in multimodal physiology and it is the only thing
here that verifies rather than assumes.

Not covered by the taps: eye tracking (no obvious signature) and EEG (motion
artefact, but messy). For those, the computed mapping stands alone — worth noting
as a limitation.

### B. Common grid

**Nothing gets resampled on the way into the bag.** Every sensor is stored at its
native rate, exactly as it arrives. The grid is chosen later, per analysis.

Why not force one rate at recording time:

- **Upsampling to the fastest rate invents data.** EDA meaningfully changes over
  seconds; stretching it to 256 Hz makes ~98% of the resulting rows fabricated,
  and multiplies file size for no information.
- **Downsampling to the slowest rate destroys everything.** The slowest stream is
  the self-report, once per segment.
- **The right resolution depends on the phenomenon**, so it cannot be fixed in
  advance:

| Signal | Timescale of the thing you are measuring |
|---|---|
| Facial EMG | ~100 ms |
| Facial expression (video) | ~100 ms |
| Pupil response | ~200–500 ms |
| Heart rate / beat-to-beat | ~1 s |
| EDA response | 1–5 s, with 1–3 s latency after the stimulus |
| Self-report label | once per segment |

**The practical consequence:** you never need to pair up individual datapoints
across sensors. You pick a window and each sensor contributes a **feature**
summarising that window — mean HR, EDA level and rise, EMG RMS, mean pupil
diameter, blink count — rather than a resampled sample. That is how multimodal
affect datasets are actually assembled, and it side-steps the whole
different-rates problem.

Grids in use:

| Purpose | Grid | Points per bag (20–35 min) |
|---|---|---|
| QC table (export) | 1 min | 20–35 rows |
| QC plots (export) | 10 s | 120–210 points |
| Rolling-window HRV (SDNN) | 5 min window, stepped 1 min | 16–31 points |
| Model training | **deferred** — likely 0.5–1 s windows | — |

Note that because the labels are per-segment, fine-grained alignment matters less
for supervised training than it does for event-locked analysis ("what happened in
the 5 s after the collision"). The ±30 ms Shimmer alignment budget is comfortable
for the former and adequate for the latter.

---

## Per-sensor sections

Template for each: **1. Connection · 2. Device config · 3. What one packet
contains · 4. Transport & logging · 5. What lands in the MCAP · 6. What the
interface shows live** — then **known issues** and **open questions**.

---

### Shimmer ECG

Status: **CLOSED for now** — code fully traced, timing behaviour verified on EDA
data from the same sender family (no real ECG recording existed at time of
writing), agreed changes and tentative export metrics decided. Reopen when the
export stub is actually built, or if the dry run contradicts anything here.

**Canonical decision:** ECG is **always Shimmer**.

#### 1. Connection

`sensor_streaming_windows/Shimmer/ShimmerEcgTcp/Program.cs` — C#, not Python.
Uses `ShimmerLogAndStreamSystemSerialPort` over a serial COM port (default
`COM8`). Bluetooth appears as a COM port, so a dropped BT link presents as a
stalled serial stream rather than an error.

Run: `dotnet run <COM_PORT> <TCP_HOST> <TCP_PORT>` — e.g. `dotnet run COM9 <server-ip> 5101`.

#### 2. Device config

Applied on `SHIMMER_STATE_CONNECTED`, then a hardcoded `Thread.Sleep(2000)`
before `StartStreaming()`:

| Setting | Value | Note |
|---|---|---|
| Sampling rate | **256.0 Hz** | Commented as the stable setting; higher rates previously caused unreliable streaming |
| Sensors | `SENSOR_EXG1_24BIT \| SENSOR_EXG2_24BIT` | Both EXG chips, 24-bit |
| `WriteEXGRate` | 4 | |
| `WriteEXGGain` | 5 | |
| Registers | `SHIMMER3_DEFAULT_ECG_REG1/2` | Stock ECG config |

None of this is recorded anywhere in the bag. See open questions.

#### 3. What one packet contains

**One `ObjectCluster` callback = one sample = one JSON line.** Built by string
concatenation (no serialiser). Timestamp fields are omitted entirely if the API
returns null:

```json
{"sensor_id":"shimmer","modality":"ecg",
 "host_ts_ms":1782825334617,
 "device_ts_raw":12263039,
 "device_ts_ms":3943472.5952148438,
 "system_ts_ms":1782825334617.5952,
 "values":{"ecg_la_ra_raw":-123456,"ecg_la_ra_cal":-1234.5678901234567,
           "ecg_ll_ra_raw":-123456,"ecg_ll_ra_cal":-1234.5678901234567,
           "ecg_vx_rl_raw":-123456,"ecg_vx_rl_cal":-1234.5678901234567}}
```

| Field | Meaning | Unit |
|---|---|---|
| `host_ts_ms` | Windows UTC at callback time | unix ms |
| `device_ts_raw` | Shimmer counter — **wraps every 8.5 min** | ticks |
| `device_ts_ms` | ShimmerAPI calibrated timestamp, unwrapped | ms since device power-on |
| `system_ts_ms` | ShimmerAPI "System Timestamp" (PC-side) — **ECG only, EDA/EMG do not send it** | ms |
| `ecg_*_raw` | ADC counts | counts |
| `ecg_*_cal` | Calibrated | **mV** |

Leads: **LA-RA**, **LL-RA**, **Vx-RL** (three electrode pairs, each raw + calibrated).

**Not sent, but read and discarded:** `exg1_status` / `exg2_status`. The C#
fetches these (`oc.GetData("EXG1 Status","RAW")`) and prints them to console but
does not put them in the JSON. The ADS1292R front end reports **lead-off
detection** in this status word — a hardware "is the electrode still attached"
flag. `[UNVERIFIED]`: exact bit layout, and whether lead-off detection is enabled
by the default ECG register config. Worth confirming — it is the cheapest
high-value quality signal available.

**Also absent:** `fs_hz`. Downstream code *infers* 256 Hz from timestamp spacing.

#### 4. Transport & logging

Every line goes to **two** sinks, unconditionally:

1. `./out/shimmer_ecg_<yyyyMMdd_HHmmss>.jsonl` on Windows, `AutoFlush = true`.
2. TCP to `TCP_HOST:5101`.

If the TCP connect fails at startup, or any write fails mid-session, the sender
prints one warning, sets `tcpWriter = null`, and **carries on writing the local
file forever**. Windows looks perfectly healthy while nothing reaches the bag.
This is the most dangerous failure mode in the chain.

Receiver: `sensor_receiving_wsl/ros2_ws/src/phys_tcp_bridge/phys_tcp_bridge/shimmer_ecg_pub.py`.
TCP server on `0.0.0.0:5101`, `listen(1)` — single client. Buffers, splits on
`\n`, `json.loads` each line, re-serialises compactly, publishes `std_msgs/String`
on `/shimmer/ecg` with queue depth 10. Unparseable lines are `except: continue`
with **no counter**. Registered as a console script, so
`ros2 run phys_tcp_bridge shimmer_ecg_pub` works.

#### 5. What lands in the MCAP

Topic `/shimmer/ecg`, type `std_msgs/String`, one message per sample at 256 Hz,
`msg.data` = the compacted JSON text above.

Size, projected from the measured EDA line length of **203.4 B** (EDA has 3 value
fields; ECG has 6 plus `system_ts_ms`):

| | Value |
|---|---|
| Bytes per line | ~350 `[UNVERIFIED — measure on the dry run]` |
| Rate | 256 msg/s ≈ 89 KB/s ≈ 5.4 MB/min |
| Per 30 min bag | **~160 MB** |
| Per 3 h session (5 bags) | **~480 MB**, ~520 MB with MCAP framing |

Two sources of waste, both visible in the sample line: key names are
retransmitted 256×/s, and floats carry full IEEE-double precision
(`-1234.5678901234567` where 4 decimal places = 0.1 µV, already finer than the
hardware LSB). Options and estimates in
[§Post-dry-run decisions](#post-dry-run-decisions).

#### 6. What the interface shows live

`ros/node.py::_shimmer_ecg_cb`:

- `sensor_data.update_sensor("ecg")` → drives the health card. Rate is estimated
  from a rolling window of the last 50 arrival times. Quality is *purely* a rate
  ratio against `expected_rate`: ≥80% "Good", ≥40% "Fair", else "Poor";
  "No Signal" after `SENSOR_TIMEOUT_SEC = 5.0` of silence.
- `live_data.append_ecg([val])` where
  `val = values.get("ecg_la_ra_cal", values.get("ecg_ll_ra_cal"))` —
  **one lead only**, deque `maxlen=750`.

So: `ecg_vx_rl_*` is recorded and never used, anywhere. And
`SENSOR_CONFIG["ecg"]` declares `expected_rate: 250.0` against an actual 256 Hz,
and `channels: ["Ch 1"]`.

**There is no live heart rate anywhere in the interface.** The buffer holds raw
mV. HR/HRV exists only in the offline script.

#### Existing offline processing

`sensor_receiving_wsl/postprocessing/shimmer_ecg_postprocess.py`, run by hand on
a session folder. Infers `fs` from `device_ts_ms` (median dt, sanity range
50–2000 Hz, falls back to `host_ts_ms`, then 256). Butterworth 0.5–40 Hz
`filtfilt`. R-peaks by MAD z-score + `find_peaks(distance=0.25*fs, prominence=3.0)`.

Writes into the session folder:

- `ecg_derived.csv` — `t_sec, host_ts_ms, device_ts_ms, system_ts_ms, ecg_cal,
  ecg_cal_median_overall, ecg_bandpass, r_peak, bpm_inst_ffill, bpm_smooth_5s`
- `ecg_summary.json` — `n_peaks, mean_hr_bpm, mean_rr_ms, sdnn_ms, rmssd_ms,
  pnn50_pct` + `fs_hz_used, lead_used, bandpass_lo_hz, bandpass_hi_hz,
  n_samples, n_valid_samples`
- `ecg_graph.png` — whole-session bandpassed trace with peaks marked

Its own docstring: *"not medical-grade peak detection… a robust sanity-check
pipeline."* Defaults to `ecg_la_ra_cal`.

#### Known issues

1. **`SENSOR_LAUNCH_CMD["ecg"]` must launch `shimmer_ecg_pub`.**
   Must be verified before a real session.
2. **Silent TCP death** in the sender (§4) with no indicator anywhere.
3. **Unparseable-line drops are uncounted** in the receiver.
4. **`expected_rate` 250 vs actual 256** — harmless for the dashboard ratio,
   wrong as a QC baseline.
5. **`fs_hz`, gain, register config, electrode placement recorded nowhere.**
6. **`exg1/2_status` read and thrown away** (§3).
7. **`ecg_vx_rl_*` recorded, never used.**
8. **One JSON object per sample** — see size table.

#### Open questions

- Keep all three leads, or drop Vx-RL? Keeping two enables cross-lead beat
  agreement as a quality check (see §Dry-run checklist); keeping three unused is
  pure cost.
- Keep `_raw` alongside `_cal`? `_cal` is a linear function of `_raw`, so raw is
  reconstructable *if* gain and reference are recorded — which they currently are
  not.
- Is lead-off detection actually enabled in the default register config?

#### Agreed changes (decided — implement, do not re-debate)

1. **Add `fs_hz` to the JSON payload.** Stops downstream code inferring the
   sample rate from timestamp spacing.
2. **Add `exg1_status` / `exg2_status` to the JSON payload.** Already read by the
   C# and thrown away. These carry the ADS1292R **lead-off detection** bits — a
   hardware statement of whether each electrode is still attached.
3. **Wire lead-off status into the interface's ECG status widget.** Today the
   widget shows a rate ratio only, which answers "is data arriving" and not "is
   the data any good" — a fully detached electrode still scores "Good" as long as
   packets keep flowing. Proposed widget: keep the arrival-rate indicator, and add
   a per-lead attachment state (`attached` / `lead-off` / `unknown`) driven by the
   status bits. This is the difference between finding out about a bad electrode
   now versus during analysis.
4. **Fix `SENSOR_LAUNCH_CMD["ecg"]`** to launch `shimmer_ecg_pub`.
5. **Fix `SENSOR_LAUNCH_CMD["ecg"]`** to launch `shimmer_ecg_pub`.
6. **Correct `expected_rate`** from 250 to 256.

`[UNVERIFIED]` before (2) and (3) can be relied on: the exact bit layout of the
status word, and whether lead-off detection is *enabled* by
`SHIMMER3_DEFAULT_ECG_REG1/2`. If the stock registers disable it, enabling it
means writing a modified register set — which changes the acquisition config, so
it needs a quick before/after check that the signal itself is unaffected.

#### Tentative export metrics (per 1-minute row, per bag)

Colour-coded on read. Thresholds are starting points to calibrate on pilot data,
not settled values.

| Column | What it is | Flag when |
|---|---|---|
| `minute_idx` | Minute from bag start | — |
| `segment_ids` | Which event(s) overlap this minute, and whether the car was parked / in a questionnaire | — |
| `coverage_pct` | Samples received ÷ expected (60 × 256) | < 95% |
| `n_gaps`, `longest_gap_s` | Steps in `device_ts_ms` beyond one sample period | any gap > 2 s |
| `flatline_pct` | Fraction of 1 s windows with near-zero variance | > 1% |
| `saturation_pct` | Samples pinned near the amplifier rails | > 1% |
| `lead_off_pct` | From `exg1/2_status`, once available | > 0% |
| `bpm_mean` | Mean heart rate | outside 40–180 |
| `rr_median_ms`, `rr_p5_ms`, `rr_p95_ms` | Median RR with spread — implausible spread exposes detector errors that a bare SDNN hides | p5 < 300 ms or p95 > 2000 ms |
| `rr_plausible_pct` | RR intervals within 0.3–2.0 s | < 95% (HRV use) / < 80% (HR only) |
| `artefact_pct` | Beats failing range or successive-difference (>20%) tests | > 20% |
| `cross_lead_agree_pct` | Beats found independently on two leads within ±50 ms | < 90% |
| `best_lead` | Which lead won on agreement + amplitude | — |
| `mains_50hz_ratio` | Power near 50 Hz ÷ total, on the **unfiltered** signal | calibrate on pilots |
| `verdict` | green / amber / red + reason | — |

Session-level (one row per bag, not per minute): `fs_effective`,
`device_host_drift_ppm`, `alignment_residual_p95_ms`, `host_ros_offset_ms`,
`tcp_dropouts`, `unparsed_lines`, `baseline_hr`, `baseline_rmssd`.

Plots (10 s grid, ~120–210 points per bag): HR, RMSSD, coverage/artefact,
plus 30 s raw waveform strips per segment for eyeball QC.

Deliberately **not** in the export — regenerated from the MCAP on demand:
per-sample waveforms, the per-beat/RR table, filtered signals.

`SDNN` caveat: conventionally a 5-minute measure. Computed per minute it is not
comparable to published values. Use a 5 min rolling window stepped every minute
(16–31 points per bag), or label it explicitly as `sdnn_1min` and only compare
within this study. `RMSSD` is valid from ~30 s, so per-minute is fine.

Baseline normalisation: report `ΔHR` and `ΔRMSSD` against the participant's own
BASELINE bag. Absolute HR spans roughly 55–95 bpm across healthy adults, so raw
values are not readable at a glance.

---

### Shimmer EDA

Status: **CLOSED for now** — code traced, ten real recordings measured, metrics
agreed. Placement, wetting and settling are **recommendations pending a bench
test**, not decisions. Reopen after that test or if the dry run contradicts
anything here.

EDA is the modality most likely to fail **silently** — every failure mode below
produces data that arrives on schedule and looks plausible on the dashboard.
That shapes every recommendation in this section.

#### 0. Hardware reality

- Shimmer GSR+ with **finger straps only** — no sole/foot attachment available.
- **Dry electrodes, no gel.** Wetted by hand with salt water.
- Planned placement: **two fingers**.

All three constrain what follows and none is negotiable without new hardware.

#### 1. Connection

`sensor_streaming_windows/Shimmer/ShimmerEdaTcp/Program.cs` — C#, same pattern as
ECG. `ShimmerLogAndStreamSystemSerialPort` over serial COM (default `COM7`).
Run: `dotnet run COM7 <server-ip> 5103`.

#### 2. Device config

Applied on `SHIMMER_STATE_CONNECTED`, then the same hardcoded 2 s sleep before
`StartStreaming()`:

| Setting | Value | Note |
|---|---|---|
| Sampling rate | **128.0 Hz** | Commented "EDA/GSR is a slow signal — 128 Hz is sufficient" |
| Sensors | `SENSOR_GSR` | |
| GSR range | **`WriteGSRRange(4)` = auto-range** | Changed from fixed range 0 — see below |
| EXG registers | `new byte[10]` placeholders | Unused by GSR, harmless |

**Range history (important context).** The range was originally **fixed at 0**:

```
a0e6d18  2026-06-30 16:20:37  "added auto range for EDA"
-  shimmer.WriteGSRRange(0);   // 10 kΩ–56 kΩ — standard EDA range
+  shimmer.WriteGSRRange(4);   // Auto-range
```

Range 0 covers **8–63 kΩ**. Dry electrodes on skin sit at hundreds of kΩ to
megaohms — far above that ceiling — so every pre-fix recording pinned at exactly
63 kΩ for its entire duration. Auto-range is the current, correct setting.
**Keep it**: with dry electrodes the resistance genuinely roams across range
boundaries, and pinning is a worse failure than switching.

The four hardware ranges:

| Range | Nominal accurate band |
|---|---|
| 0 | 8 – 63 kΩ |
| 1 | 63 – 220 kΩ |
| 2 | 220 – 680 kΩ |
| 3 | 680 – 4,700 kΩ |

#### 3. What one packet contains

One sample per JSON line. Measured average **203.4 bytes**:

```json
{"sensor_id":"shimmer_eda","modality":"eda","host_ts_ms":1782825334617,
 "device_ts_raw":12263039,"device_ts_ms":3943472.5952148438,
 "values":{"gsr_raw":697,"gsr_kohm":63,"gsr_usiemens":15.873015873015872}}
```

| Field | Meaning | Unit |
|---|---|---|
| `host_ts_ms` | Windows UTC at callback | unix ms |
| `device_ts_raw` | Shimmer counter — wraps every 8.5 min | ticks |
| `device_ts_ms` | ShimmerAPI calibrated, unwrapped — verified monotonic | ms since power-on |
| `gsr_raw` | 16-bit word: **top 2 bits = active range, lower 14 = ADC** | — |
| `gsr_kohm` | Skin resistance | kΩ |
| `gsr_usiemens` | Conductance — **exactly `1000 / gsr_kohm`, verified** | µS |

No `system_ts_ms` (ECG is the only stream that sends it).

**`gsr_usiemens` is 100% redundant** — checked across a full file, it is exactly
the reciprocal of `gsr_kohm` for every sample. Its 17 significant figures are
manufactured from a value that in the pre-fix files was the integer 63. Dropping
the field saves ~30% of every line.

**Invalid-sample marker:** `gsr_raw == 32768` (exactly 2¹⁵) →
`gsr_kohm: -1000`, `gsr_usiemens: -1.0`. Nothing filters these. A negative
conductance silently poisons any average it lands in. Four occurred at the very
start of the one good recording.

**Range is recoverable with no sender change.** `gsr_raw >> 14` gives the active
range. Verified against the good recording — range 3's lower bound decoded as
680.7 kΩ against a nominal 680, range 2's as 286 kΩ against a nominal 220.
`[UNVERIFIED]` 22 samples decoded to ranges 0/1 with single constant values,
which look like switching transients but are unexplained. This is inferred from
the data, not from documentation — confirm against the Shimmer3 spec before
relying on it.

#### 4. Transport & logging

Identical to ECG. Every line to `out/shimmer_eda_<yyyyMMdd_HHmmss>.jsonl`
(AutoFlush) **and** TCP to port 5103, with the same **silent TCP death** — one
warning, then the local file continues alone forever.

Receiver `phys_tcp_bridge/shimmer_eda_pub.py` is a near-verbatim copy of
`shimmer_ecg_pub.py`; diffed, only port (5103), topic (`/shimmer/eda`), node name
and data path differ. Same `listen(1)` single client, same uncounted
`except: continue`, same 100 ms polling loop.

#### 5. What lands in the MCAP

`/shimmer/eda`, `std_msgs/String`, 128 msg/s.

| | Value (measured) |
|---|---|
| Bytes per line | **203.4** |
| Rate | 128 msg/s ≈ 26 KB/s ≈ **1.56 MB/min** |
| Per 30 min bag | **~47 MB** |

Not a size problem. **128 Hz is heavily oversampled** — the informative content
of EDA sits below ~2 Hz. Measured: median sample-to-sample change 0.00133 µS
versus median second-to-second change 0.00430 µS, only ~3× apart. For a signal
this slow those should be far more separated, so most of the sample-to-sample
movement is noise. **Recommendation: keep the device at 128 Hz** (averaging to
1 Hz afterwards cuts noise ~11× for free) but analyse averaged data, never raw
samples.

#### 6. What the interface shows live

`ros/node.py::_shimmer_eda_cb` → `update_sensor("eda")` for the health card, plus
`live_data.append_eda([values["gsr_usiemens"]])`.

**The live view is broken.** `live_eda` is `deque(maxlen=12)` with the comment
`# EDA: 4 Hz × 3 s = 12 samples`. At the actual 128 Hz, 12 samples is
**94 milliseconds** — the operator's EDA chart is effectively a single dot. For
the modality most likely to fail invisibly, this is the worst place in the
interface to have a broken display.

Also: `SENSOR_CONFIG["eda"]` declares `expected_rate: 4.0` against an actual 128
(so the card computes 3200% and always reads "Good"), and
`channels: ["SCL","SCR","Raw"]` for a decomposition that exists nowhere in the
`SENSOR_LAUNCH_CMD["eda"] = None` — `shimmer_eda_pub` is registered and never
launched.

#### Existing offline processing

**None.** There is no EDA post-processing script anywhere in the repo.

#### What the ten real recordings show

`sensor_streaming_windows/Shimmer/ShimmerEdaTcp/out/`, all 30 June 2026.

| File | Unique kΩ | Reading |
|---|---|---|
| `145413` (27.9 MB) | 2 — only 8 and 63 | Pinned, pre-fix |
| `151511` (8.6 MB) | 2 — only 8 and 63 | Pinned, pre-fix |
| `153526`, `154143`, `154653`, `154824`, `161436`, `161735` | 1 — only 63 | Flat, pre-fix |
| `160636` (9.6 MB) | 510, all ≈ 8.07–8.08 kΩ | ≈124 µS — ~10× too high for skin; suspected **saline bridge shorting the two electrodes** |
| `162142` (7.6 MB) | 2,829, 286 kΩ → 4.5 GΩ | **Post-fix, real skin** |

Detail on the good recording — 34,053 samples, 266.0 s, exactly 128.00 Hz:

- Conductance **0.0002 – 3.4967 µS, median 0.348 µS**.
- **Resolution is excellent**: median quantisation step **0.000444 µS**, roughly
  23× finer than a 0.01 µS response threshold. Resolution is not the limiting
  factor — contact is.
- Range occupancy: **77% on range 3** (680 kΩ → 4,504,500 kΩ), 23% on range 2
  (286 – 3,138 kΩ), 22 samples on ranges 0/1.
- **25 range switches in 4.4 min** → ~170 per 30-minute bag.
- **71 sample-to-sample jumps > 0.1 µS, largest 2.03 µS.** Skin conductance
  cannot change that much in 7.8 ms — these are range-switch or contact
  artefacts, and a naive detector counts every one as a response.

Two conclusions from those numbers:

**Contact quality is the dominant problem, not configuration.** A typical
properly-wetted person runs 2–20 µS; the median here is 0.348 µS, an order of
magnitude low, with excursions to 4.5 GΩ (open circuit) and three-quarters of
samples beyond range 3's nominal ceiling. Response amplitudes scale with tonic
level, so poor wetting doesn't merely add noise — **it shrinks the signal being
measured**, pushing responses toward the noise floor.

**The switching artefacts are a symptom of the same thing.** Bad contact → very
high resistance → the reading sits on the 680 kΩ boundary → auto-range oscillates
across it → each switch leaves a discontinuity → the discontinuity looks like a
fast rise → a fast rise is exactly what a response detector fires on. Improving
the wetting should largely remove the switching too, by pulling resistance into
the middle of one range.

#### Known issues

1. **Live EDA buffer shows 94 ms** (`maxlen=12` sized for a 4 Hz assumption).
2. **`expected_rate: 4.0` vs actual 128** — the health card can never read
   anything but "Good".
3. **`channels: ["SCL","SCR","Raw"]`** advertises a decomposition that does not exist.
4. **`SENSOR_LAUNCH_CMD["eda"] = None`** — `shimmer_eda_pub` exists but is never launched.
5. **Invalid samples (`raw == 32768` → `-1000` kΩ / `-1.0` µS) are never filtered.**
6. **`gsr_usiemens` is redundant** and carries fabricated precision.
7. **Silent TCP death**, shared with every Windows-tethered sensor.
8. **No offline processing script exists.**
9. **Auto-range switching produces discontinuities** that mimic responses.

#### Recommendations pending test

None of these are settled — each needs a bench test before it becomes a decision.

- **Wetting protocol.** Use **isotonic saline (~0.9% NaCl, ≈1 tsp salt in
  250 ml)**, not arbitrary salt water — concentration directly changes measured
  conductance, so an inconsistent mix makes participants non-comparable. Wet the
  electrode surface, not the finger, and avoid liquid bridging the gap between
  the two electrodes (the suspected cause of `160636`). Same solution, same
  volume, same method, same operator, written down. Isotonic electrode **paste**
  would be better than saline if obtainable — it does not evaporate.
- **Settling period.** Dry electrodes rely on the participant's own sweat
  accumulating underneath, which is slower than chemical hydration from gel —
  expect **10–20 min** before the reading stabilises, and saline evaporation
  drifts it back the other way. Both drifts look like arousal changing when
  nothing has. Recommended order: **attach EDA electrodes first**, then consent,
  briefing and remaining sensor setup, then BASELINE. Recording the settling
  period is useful in itself — a flattening curve is the evidence you are ready.
- **Placement, in order of preference:**
  1. **Check whether the GSR+ leads accept snap-on adhesive Ag/AgCl electrodes.**
     Many Shimmer setups do; opens up placement entirely. `[UNVERIFIED]` for this
     specific unit — two minutes to check.
  2. **Try the finger straps on the toes.** They are velcro loops; the medial
     phalanges of the big and second toe are a recognised site with good gland
     density and take the sensor out of the grip problem completely. Five-minute
     fit test.
  3. **Fingers on the non-dominant hand, and quantify the artefact.** See the
     confound below.
- **Record placement in session metadata** — which hand or foot, which digits,
  wetting solution and volume, settling duration. Nothing captures any of this today.

#### The placement confound — flag for the study design

Finger and palm skin has the densest sweat glands and the largest responses, so
fingers are physiologically the right site. But the participant grips a steering
wheel with those hands: gripping presses the electrodes and hand movement drags
them, both producing fast conductance rises indistinguishable from real responses.

**The problem is not the artefact, it is that the artefact tracks the independent
variable.** Manual segments = high dominance = both hands working the wheel.
Fully automated = low dominance = hands resting. So artefact level differs
systematically across the control conditions, and a finding of "arousal differs
between manual and automated" could be partly or wholly an artefact difference.

Consequences for analysis, whichever placement is chosen:

- **SCL is the robust measure; SCR is the vulnerable one.** A response is defined
  as a fast rise; so is a grip. SCL is slow and pressure effects partly average
  out over a minute. For the manual-vs-automated comparison, lead with **SCL and
  ΔSCL**, and report SCR rate with the artefact mask applied and the limitation
  stated. Within a single control condition, SCR rate is fine.
- **Steering is already logged at 50 Hz** (`/carla/vehicle_control`), so per-minute
  overlap between grip activity and detected responses can be computed and
  reported as a covariate. That converts an unmeasured confound into a measured
  one.

#### Tentative export metrics (per 1-minute row, per bag)

Agreed. Thresholds are starting points to calibrate on pilot data.

**Validity — more important here than for ECG, because EDA fails silently:**

| Column | What it is | Flag when |
|---|---|---|
| `coverage_pct`, `n_gaps`, `longest_gap_s` | As ECG, from `device_ts_ms` | < 95%; any gap > 2 s |
| `invalid_pct` | `gsr_raw == 32768` / negative kΩ | > 0% |
| `out_of_band_pct` | Reading outside the **nominal accurate band of whichever range was active** (decoded from `gsr_raw >> 14`) | > 1% |
| `pinned_pct` | Samples sitting on a range boundary (8/63/220/680/4700 kΩ) | > 1% |
| `implausible_scl_pct` | Tonic level outside ~0.5–40 µS | > 5% |
| `range_switches` | Count, plus how many coincide with a jump | context |
| `impossible_jumps` | Consecutive-sample change beyond physiology (start ~0.05 µS) | > 0 |
| `noise_ratio` | Sample-to-sample movement ÷ second-to-second movement | near 1 = all noise |

**Science:**

| Column | What it is |
|---|---|
| `scl_mean_us` | Tonic level — the **primary** arousal measure given the confound |
| `scl_slope_us_per_min` | Drift direction; catches settling and saline evaporation |
| `scr_count` | Non-specific responses per minute — the classic arousal index |
| `scr_mean_amplitude_us`, `scr_sum_amplitude_us` | Log- or sqrt-transformed before averaging (amplitudes are skewed) |
| `scr_count_clean`, `clean_fraction` | Count from artefact-free portions only, with the fraction it rests on |
| `grip_overlap_pct` | Detected responses coinciding with high steering activity |
| `delta_scl_us`, `delta_scr_rate` | Against the participant's own BASELINE bag |

**Per bag:** `responder_flag`, range-corrected SCL (min-max normalised across the
participant's session), `fs_effective`, `device_host_drift_ppm`,
`alignment_residual_p95_ms`, `tcp_dropouts`, `unparsed_lines`.

Responder vs. electrode failure must be distinguishable: a genuine non-responder
(~10% of people) still shows a **plausible, slowly-drifting SCL**; a bad electrode
shows an implausible value or an out-of-band reading.

**Response detection.** Conventional criteria: amplitude above **0.01 µS**
(modern digital) or 0.05 µS (conservative), rise time between ~0.5 and 5 s. Two
kinds matter here:

- **Non-specific responses** — spontaneous, no identified trigger, counted per
  minute. This is what the export computes.
- **Event-related responses** — locked to a known event, detected in a window
  **1–4 s after** it (the delay is real physiology; sweat glands take about a
  second). Per event: occurred yes/no, amplitude, latency, rise time. Applies to
  the NVHA_03 collision, roadblocks, forced takeovers, coin pickups, roundabout
  confusion. **Requires the event markers** — offline analysis, not the in-lab export.

Apply the validity mask **before** detection. Never detect a response across a
data gap, a range switch, or an out-of-band stretch.

**Splitting the signal.** Proper tonic/phasic separation uses deconvolution
(cvxEDA, Ledalab-style). For the in-lab pass a filter split suffices: low-pass
~0.05 Hz for tonic, band-pass ~0.05–1 Hz for phasic, then peak-detect. Proper
decomposition offline from the MCAP later.

**Plots:** tonic level at 1 s resolution across the bag (1,200–2,100 points),
response markers overlaid, and the validity mask as a coloured band underneath so
untrustworthy stretches are visible at a glance rather than needing to be read
off a number.

**Deliberately not in the export** — regenerated from the MCAP on demand:
per-sample traces, filtered signals, per-response tables.

---

### Shimmer EMG

Status: **CLOSED for now** — code traced, configuration checked line-by-line
against the **Shimmer EMG User Guide Rev 1.12** (the authority for everything in
this section; cited by page/table below). No recordings exist yet, so all volume
figures are arithmetic, not measurement. Placement and electrode hardware are
**recommendations pending a bench test**.

Planned use: **facial EMG**, 2 channels.

#### 0. Hardware reality — settled by the user guide

**The Shimmer3 EMG Unit is a five-wire, TWO-channel device. Four EMG channels are
not possible.** Direct quotes:

- §1, p5: "The **five-wire** EMG Unit…"
- §2.3, p6: "Connections: Input Ch1N, Input Ch1P, Input Ch2N, Input Ch2P,
  Reference (Ref)."
- §3.3, p9: "for EMG measurement, **only one of the ADS1292R chips (referred to
  as "Chip1") should be active**."
- Table 3-4 footnote, p11: "Chip2 will not be enabled for EMG data collection;
  the MUX settings listed are recommended for **channel power down mode**."
- §6.2, p20 — channel assignment: `Chip1 Channel 1: J15 (Brown) – J14 (Red)`,
  `Chip1 Channel 2: J12 (Black) – J10 (White)`, `Reference: J13 (Green)`,
  **"Chip2: not active for EMG configuration."**

So Ch1 is one complete differential pair (2 electrodes), Ch2 is the other pair,
and Ref is shared. Two muscles, five electrodes. **The `d600177` four-channel
commit was correctly reverted by `957ab8d`** — the empty EXG2 values were expected
behaviour, not a bug. Do not reinstate it.

Reference voltage is **2.42 V** (§6.3, p21) — needed for raw→mV conversion.

#### 1. Connection

`sensor_streaming_windows/Shimmer/ShimmerEmgTcp/Program.cs` — C#, serial COM
(default `COM6`), TCP port 5102. `dotnet run COM6 <server-ip> 5102`.

#### 2. Device config — explicit registers, applied 2026-08-18 (pending bench test)

The historical problems (rate/gain setter calls silently overwritten by
`WriteEXGConfigurations`, 256 Hz sampling, gain 8, Chip2 enabled) are now
addressed in code. `Program.cs` builds the ten register bytes explicitly via
`BuildEmgReg()` and passes them to both the constructor and
`WriteEXGConfigurations`, so no setter-ordering issue can silently revert them:

- **512 Hz transmit** (`SAMPLING_RATE = 512.0`) — §4.1 p13, §8.1 p21. At 256 Hz
  the representable ceiling was 128 Hz, losing most of the 20–250 Hz EMG band.
  512 divides the Shimmer's 32768 Hz clock exactly; 500 does not.
- **CONFIG1 data rate = 1000 SPS** (`reg[0] bits2:0 = 011`, Table 3-2 p10) —
  internal ADC rate must be ≥ the transmitted rate; the previous 2000 SPS against
  256 Hz was an 8:1 unfiltered decimation (fold-back condition).
- **CH1SET/CH2SET PGA gain = 12** (`bits6:4 = 110`, Table 3-3 p11) — "For EMG, a
  gain value of 12 is recommended". Facial EMG runs 1–50 µV; the previous
  copied-from-ECG gain 8 wasted most of the range.
- **Chip2 dropped from the sensor bitmap** (`SENSOR_EXG1_24BIT` only, §3.3 p9) —
  its channels were transmitted as zeros/noise, consuming Bluetooth bandwidth
  directly relevant to whether 512 Hz streams reliably. Chip2's register array is
  passed through unmodified (the guide's channel power-down config).
- **Lead-off detection enabled on Chip1** — see the lead-off section below.

`[Bench-test]` whether dropping `SENSOR_EXG2_24BIT` changes the packet layout or
the resolution of `SignalNames.EMG_CH1/EMG_CH2`, and that the signal is unaffected
with the LOFF comparators on (use the internal test signal below).

#### 3. What one packet contains

One sample per JSON line:

```json
{"sensor_id":"shimmer_emg","modality":"emg","fs_hz":512.0,"host_ts_ms":…,
 "device_ts_raw":…,"device_ts_ms":…,
 "values":{"emg_ch1_raw":…,"emg_ch1_cal":…,"emg_ch2_raw":…,"emg_ch2_cal":…,
           "exg1_status_raw":…,"exg2_status_raw":null}}
```

`exg1_status_raw` is the Chip1 lead-off status byte (see the lead-off section
below); `exg2_status_raw` is always `null` (Chip2 powered down) and is kept for
schema parity with the ECG sender.

`_cal` in **mV** (line 157 labels it). No `system_ts_ms`.

Conversion (§4.2, p13): `EMG_mV = (ADC_output − offset) / (sensitivity × gain)`,
with `sensitivity` derived from Vref = 2.42 V and 2²⁴. Nominal offset is 0 and
"for most applications these values are sufficiently accurate." So **`_cal` is a
pure linear function of `_raw`** — one of the two is redundant. Since `_raw` is a
short integer and `_cal` is a long float, **dropping `_cal` saves more bytes than
dropping `_raw`**, provided gain, offset and Vref go into session metadata.

Optional per-channel calibration if better accuracy is needed: short Ch1P to Ch1N
and take the mean for offset (§4.2 p14); apply a ±1 mV sine at 0.05–159 Hz for
gain.

#### 4. Transport & logging

Identical to ECG/EDA. Local `out/shimmer_emg_<ts>.jsonl` + TCP 5102, same silent
TCP death. `shimmer_emg_pub.py` diffed against `shimmer_ecg_pub.py` — only port,
topic, node name and data path differ.

#### 5. What lands in the MCAP

`/shimmer/emg`, `std_msgs/String`. Projections (~250 B/line, 4 value fields, no
`system_ts_ms`):

| Config | Per 30-min bag |
|---|---|
| 256 Hz, current format | ~115 MB |
| **512 Hz, current format** | **~230 MB** |
| 512 Hz, drop `_cal` | ~145 MB |
| 512 Hz, drop `_cal` + zstd | **~15–25 MB** |
| 512 Hz, batched + zstd | ~5 MB |

So 512 Hz is affordable — the earlier ~700 MB figure was for four channels at
1000 Hz, which the guide rules out anyway.

#### 6. What the interface shows live

`_shimmer_emg_cb` (node.py) → `update_sensor("emg")` + `live_data.append_emg(ch1,
ch2)` (both channels on the dashboard chart) + lead-off decode of
`exg1_status_raw` via `_EMG_EXG1_BITS` → `update_channel_quality("emg", …)`.

`SENSOR_CONFIG["emg"]`: `expected_rate: 512.0` (matches the sender) and
`channels: ["Cor+", "Cor-", "Zyg+", "Zyg-", "Ref"]` — per-electrode badge keys
that must stay in sync with `_EMG_EXG1_BITS`, since `update_channel_quality`
silently drops keys not in this list.

#### Existing offline processing

**None.**

#### Filtering guidance (from the guide, §5.1 p15)

- **High-pass ≥ 5 Hz is "highly recommended"** — the ADS1292R is DC-coupled, so
  without it you get unbounded baseline drift.
- **Band-pass** typically 20 Hz low cut, 400–800 Hz high cut. At 512 Hz sampling
  the usable high cut is ~250 Hz, which the guide says holds the majority of the
  signal.
- **50 Hz notch** for mains — but with the guide's own caveat: "Notch filtering of
  an EMG signal is **not recommended** if the filter cut-off frequency lies within
  the bandwidth of interest as it will remove EMG signal of interest along with the
  noise. In such cases it is recommended to take measures to reduce the levels of
  noise **at the noise source**." 50 Hz sits squarely inside the EMG band, so
  electrode contact and lead routing matter more here than for any other sensor.
- **Linear envelope** (§5.2 p16): full-wave rectify then low-pass at 1–10 Hz, or a
  moving RMS/mean — the guide illustrates a **100 ms window**.
- **Normalisation** (§5.4 p18): maximum voluntary contraction, to make amplitudes
  comparable across participants.
- **Median frequency** (§5.5 p18) is the only way to track fatigue: "the amplitude
  of an EMG signal/linear-envelope does not necessarily reduce as a muscle fatigues,
  therefore frequency analysis is the only method".

#### Lead-off detection — ENABLED 2026-08-18, deviating from the recommended config

§8.2, p21: "A disconnected electrode or connector (lead-off) … **can be detected
by the ADS1292R chip**. Further information on this advanced functionality **will
soon be provided by Shimmer**." Shimmer's recommended register set has it **off**
(`LOFF_SENS` = 0, `RLD_LOFF_SENS` = 0, Table 3-1 / Table 3-6 p12), so we now
deliberately deviate, using the ADS1292R datasheet directly, mirroring the ECG
sender's `BuildEcgReg`: CONFIG2 bit 6 (comparators on), LOFF = DC 22 nA with
90%/10% thresholds, `RLD_SENS` bit 4 (Ref lead-off sense), `LOFF_SENS` low nibble
= `0x0F` (all four inputs). Chip1 only; Chip2 is powered down.

The status byte lands in `exg1_status_raw`. Expected bit layout, from the
ADS1292R `LOFF_STAT` register — `[UNVERIFIED]` on hardware, Shimmer publishes no
EMG equivalent of the ECG guide's Table 3-12 (bit = 1 → lead-off):
bit0 = Ch1P (J15 Brown), bit1 = Ch1N (J14 Red), bit2 = Ch2P (J12 Black),
bit3 = Ch2N (J10 White), bit4 = RLD/Ref (J13 Green), bit7 = device ready.
Common values: 128 all connected, 159 all off, 129 Ch1P off.

Dashboard decode: `_shimmer_emg_cb` (`_EMG_EXG1_BITS`, node.py) → five badges on
the EMG card (Cor+, Cor-, Zyg+, Zyg-, Ref — Ch1 = corrugator pair, Ch2 =
zygomaticus pair). `[Bench-test]` unplug each lead in turn and confirm the badge
mapping, and confirm signal quality is unaffected with the comparators on.

#### Free hardware self-check — the internal test signal

§3.3 p12 + §8.1 p21: each chip can output an internal **1 Hz square wave at
±1 mV** (or DC) by setting `INT_TEST`/`TEST_FREQ` in CONFIG2 and the MUX bits to
`0000`. "If all channels are outputting the test signal properly, your EMG Unit is
functioning correctly."

This is a definitive amplifier/electronics check that needs no participant and no
electrodes, and it distinguishes "the unit is broken" from "the electrodes are
badly placed" — worth building into the pre-session routine for every session.

#### Recommendations pending test

- **Electrode size — likely a purchase.** §3.2 p9: "The electrode material should
  be Ag/AgCl and the ideal centre to centre inter-electrode distance … is **20mm**.
  The electrode size **should not exceed 10mm**." But §2.2 p6 lists the shipped and
  "validated" electrodes as Covidien Kendall **24 mm** and **35 mm** and Ambu Blue
  Sensor T — all of which exceed the guide's own 10 mm limit. Facial muscles are
  small and adjacent, so a 24 mm electrode on a cheek spans several muscles and you
  record a blend rather than zygomaticus. **Check what is actually in the kit; small
  (≤10 mm) fEMG electrodes are a cheap separate purchase and materially change the
  data.**
- **Muscle selection.** With two channels the canonical valence pair is
  **corrugator supercilii** (medial brow, frowning, negative valence) and
  **zygomaticus major** (cheek, smiling, positive valence) — which maps directly
  onto the study's valence axis. Placement rules from §3.2 p9: parallel to the
  muscle fibres, near the centre; **not** on the tendon, **not** on the motor point,
  **not** on the outside edges (crosstalk).
- **Reference placement — the guide and facial-EMG practice diverge.** §3.2 p9
  recommends "an electrically neutral point … as far away as reasonably possible …
  Bony prominences such as those at the ankle and the wrist". That advice is written
  for limb muscles. For **facial** EMG, a wrist or ankle reference means a very long
  lead loop from face to limb, which acts as an antenna for mains and picks up the
  heartbeat. Standard facial-EMG practice puts the reference on the **mastoid
  (behind the ear), earlobe or centre of the forehead**. Recommend the mastoid, and
  bench-test both against the 50 Hz metric before committing.
- **Skin prep** (§4.1 p13): clean with alcohol or sanitiser; shave obstructing hair.
  Add makeup and moisturiser to that list — this is the one site where participants
  are likely to arrive wearing both, and both destroy contact.
- **MVC / functional check before BASELINE.** ~30 s: frown hard 3 s, relax, smile
  hard 3 s, relax, twice. Does two jobs — verifies each electrode is on the muscle
  it is supposed to be on (if frowning does not move Ch1, the placement is wrong,
  and you learn that in minute one rather than in analysis), and provides the
  per-participant normalisation scale the guide calls for in §5.4. Fits alongside
  the EDA settling period.

#### The speech confound — flag for the study design

**PVHA_04 and PVHA_05 require the participant to speak lane-change commands aloud**,
plus PVHA_04's guided voice-practice section. Speaking contracts the muscles around
the mouth, and **zygomaticus major sits beside the mouth** — so in exactly those two
segments the smile channel is dominated by speech rather than affect. Speech volume
is not constant across the other segments, so **the artefact tracks the
manipulation**, structurally the same problem as the EDA grip confound.

Both mitigations use data already being recorded:

- **Speech mask** — `/audio_db` publishes a per-chunk dB level at ~10 Hz, a
  ready-made speech-activity signal. Exclude or flag EMG inside speech intervals.
- **Blink mask** — orbicularis oculi sits immediately next to corrugator, so blinks
  contaminate the frown channel. `/ear_mar` already publishes MediaPipe blink
  detection.

Neither needs new hardware; both need the timestamps aligned.

#### Tentative export metrics (per 1-minute row, per bag, per channel)

Agreed. Thresholds to calibrate on pilot data.

**Validity:**

| Column | What it is | Flag when |
|---|---|---|
| `coverage_pct`, `n_gaps`, `longest_gap_s` | As ECG, from `device_ts_ms` | < 95%; any gap > 2 s |
| `saturation_pct` | Samples clipped at the amplifier rails | > 1% |
| `flatline_pct` | Near-zero variance windows — electrode detached | > 1% |
| `baseline_drift_uv` | DC-coupled front end; drift = electrode polarisation | context |
| `mains_50hz_ratio` | Power near 50 Hz ÷ total, **pre-filter** | calibrate; cannot be notched away |
| `noise_floor_uv` | RMS during parked questionnaire minutes (natural quiet period) | context |
| `median_frequency_hz` | **Is this EMG at all?** Real muscle is a broad peak at 50–150 Hz; mains is a spike at exactly 50 Hz; movement artefact is all below 20 Hz | outside 40–200 Hz |
| `lead_off_pct` | From `exg1_status_raw` (LOFF registers enabled 2026-08-18, bit map pending bench verify) | > 0% |

**Science:**

| Column | What it is |
|---|---|
| `rms_envelope_uv` | Band-pass → rectify → RMS over 100 ms windows → mean. The primary measure (§5.2) |
| `envelope_baseline_corrected`, `_log` | Relative to rest, log-transformed (distributions are skewed) |
| `pct_mvc` | Normalised to the participant's MVC check (§5.4) |
| `burst_count` | Activations above baseline + k·SD lasting ≥ ~100 ms — analogous to the SCR count |
| `speech_overlap_pct`, `blink_overlap_pct` | Artefact covariates from `/audio_db` and `/ear_mar` |
| `valence_index` | Standardised zygomaticus − standardised corrugator; a single-number valence measure mapping onto the study axis |

**Per bag:** `mvc_check_passed` per channel, `fs_effective`,
`device_host_drift_ppm`, `alignment_residual_p95_ms`, `tcp_dropouts`,
`unparsed_lines`, plus the register configuration used, verbatim.

**Plots:** both channels' envelopes at 1 s resolution across the bag, with the
speech and blink masks as coloured bands underneath.

**Deliberately not in the export** — regenerated from the MCAP: per-sample traces,
filtered signals, per-burst tables.

---

### Emotiv EEG (Flex / EPOC X)

Status: **CLOSED for now** — code traced, and a real 57-minute EPOC recording
measured in detail. That recording contains **no brain signal** (proven below), so
signal-quality thresholds remain uncalibrated, but it does validate the transport
path and the quality stream. Contact protocol is a **recommendation pending test**.

Best-engineered subsystem in the sensor stack: 12 small well-scoped commits, the
only receiver that counts its own dropped lines, and the only sensor whose
`expected_rate` currently matches reality.

#### 0. Hardware reality

- **Emotiv EPOC X (14 channels) or Flex 2 (32 channels) — never both in the same
  session** (owner decision). One active EEG topic pair per bag.
- Which device a participant wears depends on counterbalancing.
- **Saline-wetted felt pads** (EPOC X). Owner will **re-wet frequently** — see the
  contact gate below, this is the single determinant of whether EEG exists at all.
- **Sampling rate: to be standardised at the same value for both devices** (owner
  decision). Number not yet fixed — **recommend 128 Hz**, see §5.

#### 1. Connection

`sensor_streaming_windows/Emotiv/emotiv_eeg_sender.py` — Python, and it does **not
talk to the headset**. It subscribes to two LSL outlets published by **EmotivPRO**:

- `EmotivDataStream-EEG` — continuous samples
- `EmotivDataStream-EEG-Quality` — per-electrode contact quality, ~2 Hz

Each outlet gets its own thread, TCP socket and JSONL backup file, so one failing
does not stop the other. `--device flex` → ports 5110 (EEG) / 5111 (quality);
`--device epoc` → 5112 / 5113.

**Manual per-session prerequisite with no programmatic check:** EmotivPRO running,
headset recognised, *both* EEG and EEG Quality checkboxes ticked under Settings →
Lab Streaming Layer → Outlet, and "Start" clicked. If the quality checkbox is
missed, the EEG stream still works and the only thing that can tell you the data
is unusable silently disappears.

Channel labels and nominal rate come from LSL metadata (`read_channel_labels`,
`nominal_srate()`); neither is hardcoded, and neither is recorded anywhere.

#### 2. What one packet contains

`channels: dict(zip(labels, sample))` — so whatever EmotivPRO puts in the outlet
passes through verbatim. Measured from the real EPOC file, that is **19 entries,
not 14**:

```json
{"lsl_timestamp":1035997.1129351,"host_unix_ts":1783430724.9258296,
 "channels":{"Timestamp":1783430724.6947,"Counter":68.0,"Interpolate":0.0,
             "AF3":3551.923,"F7":3660.641,"F3":3409.872,"FC5":3503.205,
             "T7":3950.641,"P7":4066.41,"O1":4093.077,"O2":4100.0,
             "P8":4216.026,"T8":4245.513,"FC6":3425.128,"F4":4322.821,
             "F8":3453.846,"AF4":3323.077,
             "HardwareMarker":0.0,"Markers":0.0}}
```

| Field | Meaning | Value |
|---|---|---|
| `lsl_timestamp` | LSL clock — monotonic, relative | float s |
| `host_unix_ts` | `time.time()` when the script pulled the sample | unix s |
| `channels.Timestamp` | **EmotivPRO's own acquisition time** — the best absolute anchor | unix s |
| `channels.Counter` | EmotivPRO sample counter, cycles 0→127 — **free drop detection** | 0–127 |
| `channels.Interpolate` | EmotivPRO flag: "this sample was invented to fill a gap" | 0 / 1 |
| 14 or 32 electrodes | µV with a large per-channel DC offset (3323–4316 µV observed) | float |
| `channels.HardwareMarker`, `.Markers` | Event-mark slots. **Not pursued** (owner decision) | 0.0 |

Quality payload has the same shape, with `Timestamp`, `BatteryPercent`, `Overall`,
`SampleRateQuality` plus the same electrodes carrying **0–4** scores.
`_EMOTIV_QUALITY_MAP` (`ros/node.py`): `0 offline · 1 bad · 2 poor · 3 fair ·
4 good`. Raw values are preserved in the bag; the mapping is dashboard-only.

**No device field, no sample rate, no channel count in the payload** — and that is
**correct** (owner decision): the topic name distinguishes the devices and the key
names give the montage, so repeating a label 128×/s is waste. Those facts belong in
**session metadata**, once per session.

#### 3. Transport & logging

Local JSONL (`buffering=1`) plus TCP. **This sender has reconnect + buffered
replay** (2026-08-20): `TcpStreamer` — one per stream — queues every line in a
byte-capped drop-oldest buffer (100 MiB EEG ≈ 10.7 min, 8 MiB Quality ≈ 2.4 h)
and a dedicated writer thread owns the socket (1.5 s connect/send timeout, 2 s
retry), so the LSL pull loop can never block on socket state and a receiver
outage shorter than the cap reaches the bag after reconnect ("reconnected,
flushing N"). Drops are counted and logged. Counters are queue-level, not
delivery-level — on a silent peer death the kernel send buffer (~64–256 KiB)
is lost uncounted — so the JSONL backup stays the ground truth. The pull loop
also survives `pull_sample` exceptions by re-resolving the outlet (previously
a raise killed that stream's thread while the process kept running).

#### 4. Receiver

`emotiv_eeg_bridge/_receiver.py`, shared by four thin entry-point wrappers
(`eeg_{flex,epoc}_pub`, `eeg_{flex,epoc}_quality_pub`), all registered as console
scripts. Notably better than `phys_tcp_bridge`:

- **Counts malformed lines** (`_dropped_lines`) and logs them.
- **Reconnects without a node restart** (1 s accept timeout in the loop).
- **Heartbeat every 5 s** with sample counts.
- Explicit RELIABLE / KEEP_LAST depth-10 QoS.

Same `spin_once(timeout_sec=0.1)` + `pump_tcp()` polling loop, so bag timestamps
clump identically to Shimmer. And the drop counter and heartbeat go to the **ROS
log only** — neither reaches the bag, so both are lost unless stdout is captured.

#### 5. What lands in the MCAP

Four topics: `/physio/eeg/{flex,epoc}` and `/physio/eeg/{flex,epoc}/quality`.

Measured on the EPOC file: **376.2 B/line**, 2.89 MB/min.

| Device / rate | Per 30-min bag |
|---|---|
| EPOC X, 14 ch @ 128 Hz | **~87 MB** (measured) |
| Flex, 32 ch @ 128 Hz | ~145 MB (projected, ~630 B/line) |
| Flex, 32 ch @ 256 Hz | **~290 MB** (projected) |

**Flex is the single heaviest topic in the whole system**, ahead of ECG.

**Recommended rate: 128 Hz for both devices.** At 128 Hz the analysable band
reaches ~50 Hz, covering delta, theta, alpha, beta and low gamma — everything used
for frontal alpha asymmetry, engagement indices and arousal work. 256 Hz doubles
the largest topic to buy a gamma band that is contentious in affect research, sits
on the mains frequency, and is heavily contaminated by scalp muscle in a task where
participants move their heads. Values also carry pointless precision
(`3551.923` — sub-microvolt on a signal whose noise floor is several µV); rounding
to one decimal plus zstd should bring Flex well under 30 MB.

Whatever rate is chosen, **update `SENSOR_CONFIG`** — it currently declares 256.0
for flex and 128.0 for epoc, and EEG is the only sensor whose `expected_rate` is
currently correct.

#### 6. What the interface shows live

The **data** callbacks (`_eeg_flex_cb`, `_eeg_epoc_cb`) are **heartbeat only** —
`update_sensor()` and nothing else. They never parse a sample. There is **no EEG
entry in `live_data` at all** and **no EEG waveform anywhere** in the interface.

The **quality** callbacks do the real work: `_handle_eeg_quality` parses `channels`,
maps 0–4 to status strings, sets `impedance: None`, and calls
`update_channel_quality`, which filters to the channels in `SENSOR_CONFIG` and
feeds the head-map in `status.html`.

For 14–32 channels, not drawing waveforms is defensible. But it makes the head-map
the operator's **only** window into EEG, which makes it load-bearing.

`CMS` / `DRL` in `_EPOC_CHANNELS` and `_FLEX_CHANNELS` are **intentional** —
`status.html:594` has a `REFERENCE_CHANNELS` set that skips them and paints them as
reference markers. Not phantom entries.

#### Existing offline processing

**None.** `docs/eeg_integration.md` promises a `postprocessing/eeg_check.py`; it
does not exist. That doc also describes a single `/physio/eeg` topic and ports
5102/5103, both superseded by the flex/epoc split actually implemented.

#### What the real recording shows

`logs/epoc_eeg_2026-07-07_15-25-24.jsonl` — 438,609 samples, 165,011,725 bytes,
**57.08 min**, measured **128.065 Hz**. Owner confirms the session was **half bench,
half on-head**.

**Transport is flawless.** The `Counter` field across all 57 minutes:

- **435,181 steps of exactly +1**
- **3,427 wraps of exactly −127**
- 435,181 + 3,427 = 438,608 = **every single transition. Zero anomalies.**

And `Interpolate` is `0.0` on **all 438,609 samples** — EmotivPRO never had to
invent one. Zero dropped samples, zero interpolated samples, 57 minutes. The
cleanest data path in the stack, and `Counter` gives exact drop detection for free
(the Shimmer streams have no equivalent — drops must be inferred from timestamps).

**Every electrode reported quality 0 for the entire recording.** 6,854 quality
samples at **2.001 Hz**; all 14 electrodes `0.0` for 100% of them; `Overall` `0.0`
throughout; `SampleRateQuality` `1.0` throughout; `BatteryPercent` walked 46 → 34
across 13 distinct values (so the stream is parsed correctly — the zeros are real).

**Independent spectral test confirms there is no brain signal — including in the
on-head half.** Real EEG has a 1/f spectrum: most power in the slowest rhythms,
falling as frequency rises, usually with an alpha bump at 8–13 Hz. Twelve 30-second
windows spread across the full 57 minutes, measuring O1 power at 1–4 Hz against
30–45 Hz (real occipital EEG ≈ **+15 to +25 dB**):

| Window | t (min) | O1 low−high | |
|---|---|---|---|
| 0 | 0.0 | −17.9 dB | noise |
| 2 | 10.3 | −3.0 dB | noise |
| 4 | 20.6 | −3.1 dB | noise |
| 6 | 30.9 | −14.2 dB | noise |
| 8 | 41.2 | −1.5 dB | noise |
| 10 | 51.4 | −1.4 dB | noise |
| 11 | 56.6 | −12.3 dB | noise |

Every window negative. Alpha share at O1 stayed at **0.74–1.49%** where 15–40%
would be expected. And there is **no step change** anywhere marking a bench→head
transition — the character is uniform from minute 0 to 57.

Two conclusions:

1. **The quality stream is trustworthy.** It said "offline" and an independent test
   agrees completely. It can be relied on as the headline EEG quality metric rather
   than second-guessed. (Contrast EDA, where nothing flagged the failure.)
2. **Being on a head is not sufficient.** Dry pads read zero whether or not the
   headset is worn. The on-head half of this recording had no usable contact, so the
   wetting protocol is not a nice-to-have — it decides whether EEG exists.

The 30–45 Hz dominance is most likely **scalp and temporal muscle activity**, which
sits in exactly that band and is picked up readily by a poorly-coupled electrode on
a head.

**EmotivPRO is NOT notching the mains** — power at 50 Hz (43.43 dB) is *higher* than
at 48 Hz (37.35) and 51 Hz (36.32). So `mains_50hz_ratio` is a measurable metric for
EEG. There is a roll-off above ~50 Hz, which is the normal anti-alias filtering at
128 Hz. `[UNVERIFIED]` whether a high-pass is applied — could not be ruled out from
the data, and if one is, the "raw" EEG in the bag is already filtered in a way that
cannot be undone.

#### The three clocks — with measured evidence of NTP moving mid-session

Elapsed time across the same 57 minutes, per clock:

| Clock | Elapsed |
|---|---|
| `lsl_timestamp` | 3424.8884 s |
| EmotivPRO `Timestamp` | 3424.8870 s |
| `host_unix_ts` | **3424.7911 s** |

The two device-side clocks agree to **1.4 ms over 57 minutes**. The Windows wall
clock disagrees with both by **97 ms** (~28 ppm), running slow. Both LSL's clock and
`time.time()` come from the same machine, so they should not diverge at all — the
explanation is that `time.time()` is NTP-corrected and **NTP was slewing it during
the recording** while LSL's monotonic timer was not. Direct measured evidence for
the NTP requirement in [§Synchronisation strategy](#synchronisation-strategy).

**Pipeline latency: `host_unix_ts` minus EmotivPRO `Timestamp` = 231 ms at the
start, 135 ms at the end** (the change matching the clock slew). So aligning EEG by
`host_unix_ts` puts it roughly **200 ms late** — disqualifying for event-locked
analysis, where features are tens of ms wide.

**Use `channels.Timestamp` as the absolute anchor for EEG.** It is device-side,
agrees with the LSL clock to 0.4 ppm, and is already in the payload — currently
buried inside the `channels` dict alongside the electrodes.

#### Known issues

1. **`/emotiv/channel_status` is in `BAG_TOPICS` (config.py:108) and nothing
   publishes it.** The string appears in exactly one place in the whole repo.
2. **`update_eeg_channels()` (`sensor_data.py:268`) is dead code** — never called.
   Its impedance thresholds (<15 / <30 / <100 kΩ) are unreachable, and irrelevant
   anyway since Emotiv's quality outlet carries no impedance.
3. **Sender docstring says "~256 Hz"** — right for Flex, wrong for EPOC (measured
   128.065 Hz).
4. **The EEG Quality checkbox is a silent single point of failure** — miss it in
   EmotivPRO and the only usability signal vanishes while data keeps flowing.
5. **Dropped-line count and heartbeat never reach the bag** (ROS log only).
6. **No live EEG waveform or amplitude display** — head-map only.
7. **`docs/eeg_integration.md` is stale** (single `/physio/eeg` topic, ports
   5102/5103, promised `eeg_check.py` absent).

#### Decided

- One EEG device per session; never both.
- No device / rate / channel-count field in the payload — session metadata instead.
- Same sampling rate for both devices; **recommend 128 Hz**, number to confirm.
- Marker injection **not pursued** for now (owner decision). Recoverable later: it
  would need EmotivPRO's Cortex API, and it would be the only mechanism that puts an
  event and the EEG on the same clock with zero alignment error.
- Frequent re-wetting of the pads during the session.

#### Recommendations pending test

- **A contact gate before recording starts, with a numeric pass criterion** — not a
  glance at the head-map. Suggested: **at least 12 of 14 electrodes (or 28 of 32) at
  quality ≥ 3** before the Start button is enabled. The head-map already receives
  everything needed to enforce this. Given that 100% of the only existing recording
  fails this test, it is the highest-value single addition for EEG.
- **A mid-session re-check** at each quadrant boundary, since pads dry out over a
  ~3 h session and the bags are per-quadrant anyway.
- **Battery tracking** — it fell 46 → 34% in one hour here, so a 3 h session is a
  real risk. `BatteryPercent` is already in the quality payload.
- **Check whether EmotivPRO applies a high-pass to the LSL outlet**, and whether it
  can be disabled. If it does, the bagged "raw" EEG is pre-filtered irreversibly.
- **Record the EmotivPRO version** in session metadata — outlet naming and filtering
  behaviour are version-dependent (`f9afb7f` was a fix for exactly that).

#### Tentative export metrics (per 1-minute row, per bag)

**Validity** — unusually, the hardest question is already answered by the device:

| Column | What it is | Flag when |
|---|---|---|
| `pct_electrodes_good` | Electrodes at quality ≥ 3. **The headline number** — authoritative, not inferred | < 85% |
| `worst_electrodes` | Which specific sites are bad — actionable during setup | — |
| `overall_quality`, `sample_rate_quality` | From the quality stream | `Overall` = 0 |
| `counter_gaps` | Dropped samples from `Counter`. Free and exact | > 0 |
| `interpolated_pct` | From `Interpolate` — samples EmotivPRO invented | > 1% |
| `battery_pct` | Discharge tracking | < 20% |
| `spectral_shape_ok` | Does power fall with frequency as brain signal must? **This is the check that caught the bench recording** — keep it alongside Emotiv's own metric, they are independent | 1–4 Hz not > 30–45 Hz |
| `mains_50hz_ratio` | Confirmed measurable — no notch applied | calibrate on pilots |
| `flatline_pct`, `railed_pct` | Per channel | > 1% |
| `clock_offset_ms` | `host_unix_ts` − EmotivPRO `Timestamp`; tracks the ~200 ms latency and NTP movement | drift > 50 ms within a bag |

**Science** — per channel or region:

| Column | What it is |
|---|---|
| `band_power_{delta,theta,alpha,beta,gamma}` | Absolute and relative |
| `frontal_alpha_asymmetry` | log(right α) − log(left α); classic approach/withdrawal and valence index. EPOC X gives the standard F3/F4 and AF3/AF4 pairs |
| `theta_beta_ratio`, `engagement_index` | Arousal / workload proxies common in driving research |
| `alpha_suppression` | Relative to BASELINE — arousal |
| `clean_fraction` | Proportion of the minute surviving artefact rejection. **Every band-power number needs this beside it** — EEG in a driving task is heavily contaminated |
| `blink_overlap_pct`, `speech_overlap_pct`, `head_motion_pct` | Cross-modal artefact masks from `/ear_mar`, `/audio_db`, and camera or steering activity |
| `delta_*` vs BASELINE | Absolute band power varies enormously between people — skull thickness alone changes it several-fold |

**Per bag:** which device, sampling rate, channel list, EmotivPRO version,
`contact_gate_passed`, `fs_effective`, `lsl_host_drift_ppm`,
`pipeline_latency_ms`, `tcp_reconnects`, `dropped_lines`.

**Deliberately not in the export** — regenerated from the MCAP: per-sample traces,
filtered signals, per-epoch tables.

---

### Camera — RealSense RGB / Depth / IR

Status: **CLOSED for now** — code traced end to end. No recordings exist, so all
volume figures are arithmetic. **This is the messiest sensor in the stack and by far
the largest.** Two items are time-critical (frame alignment, IR redundancy).

#### 0. Hardware and stream config

Stock `realsense2_camera` driver, RealSense **D435**, configured in
`rs_vision_bridge/launch/rs_vision_bridge.launch.py`:

| Stream | Profile | Enabled | Notes |
|---|---|---|---|
| Colour | **848×480 @ 60**, `color_format: MJPEG` | yes | MJPEG chosen for USB/WSL bandwidth |
| Depth | 848×480 @ 30 | **yes** (default `true`) | Recorded nowhere — see §4 |
| Infra1 | 848×480 @ 30 | yes | The IR stream |
| Infra2, accel, gyro | — | no | |
| `depth_module.emitter_enabled` | **1 = on** | | Speckles the IR image — see §5 |

`rgb_camera.enable_auto_exposure: True`, `align_depth.enable: False`.

#### 1. Three nodes, and one of them is mislabelled

The launch file starts **three** nodes: `realsense2_camera`, `rs_bridge_node`, and
`mediapipe_node`. A comment block reads *"2 · rs_vision_bridge — DISABLED (no
processing needed without depth)"* and the entry in the `LaunchDescription` reads
`bridge_node,  # un-comment when bridge (without dashboard) is needed`.

**Both comments are wrong: the node is in the actions list and does launch.**
`docs/README.md` repeats the claim ("currently disabled in launch"). This matters
because `rs_bridge_node` is what produces the ~5 GB/bag JPEG topic in §3.

`rs_bridge_node`'s own docstring is also stale: it says the node synchronises colour
and depth with `message_filters.ApproximateTimeSynchronizer`, but the code uses two
independent subscriptions (with an in-code comment explaining why), and the declared
`sync_slop` parameter is read, logged, and **never used**.

#### 2. Topic map

| Topic | Publisher | In bag? |
|---|---|---|
| `/camera/realsense2_camera/color/image_raw` | driver | no |
| `/camera/realsense2_camera/depth/image_rect_raw` | driver | no |
| `/camera/realsense2_camera/infra1/image_rect_raw` | driver | no |
| `/camera/image_raw` | rs_bridge relay of colour | no |
| `/realsense/depth/image_rect_raw` | rs_bridge relay of depth | no |
| **`/camera/color/compressed`** | rs_bridge, JPEG q85, **60 Hz** | **YES — see §3** |
| `/camera/mediapipe_annotated` | mediapipe preview | no |
| **`/ear_mar`** | mediapipe metrics | **YES** |
| **`/camera/sync`** | **nobody — see §6** | yes (empty) |

`mediapipe_node` declares a `/camera/color/compressed` publisher (line 86) and
never publishes to it — dead declaration, so there is **no** topic collision with
rs_bridge.

#### 3. Where the data actually goes — and the size problem

Frames are **not** in the MCAP as images. Two paths exist:

**Path A — MP4 sidecars**, written by `core/recorder.py` from callbacks in
`ros/node.py`: `<bag>_video.mp4` (RGB) and `<bag>_ir.mp4`.

**Path B — `/camera/color/compressed` inside the MCAP**, published by
`rs_bridge_node._color_callback` on **every** colour frame:

```python
ok, buf = cv2.imencode(".jpg", arr, [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality])
```

At 848×480 a quality-85 JPEG is roughly 40–60 KB. At 60 FPS:

> 60 × ~50 KB ≈ **3 MB/s ≈ 180 MB/min ≈ 5 GB per 30-minute bag**

| Item | Per 30-min bag |
|---|---|
| `/camera/color/compressed` in MCAP | **~5 GB** |
| `<bag>_video.mp4` (RGB) | ~1–2 GB |
| `<bag>_ir.mp4` | ~0.5–1.5 GB |
| Depth | 0 — discarded |
| **Total** | **~7–8 GB per bag → ~35–40 GB per participant** |

For scale: every physiological topic combined is well under 1 GB. **Video is ~95% of
the dataset.** At 30 participants that is roughly 1–1.2 TB, which makes it a
procurement question rather than a tuning question. `[UNVERIFIED]` — the JPEG figure
is arithmetic; measure it in the dry run before buying disks.

#### Decision — keep both (owner)

Both the MP4 and the in-bag JPEG sequence are retained, on the grounds that **MP4
files can corrupt** (prior experience). If only one could be kept it would be the
images.

That reasoning is sound, and worth recording *why*: an MP4's index is written when
the file is closed, so an unclean stop can render the entire file unreadable.
MCAP is append-only and chunk-indexed, and `ros2 bag` can usually recover a
truncated file — so **JPEG-in-MCAP genuinely is the more robust copy.**

Two consequences of that decision, which matter more than the storage cost:

- **IR has no redundancy at all.** `/camera/color/compressed` is **colour only**. IR
  exists solely as `<bag>_ir.mp4` — the fragile format, with no timestamps, no frame
  index, and no second copy. **Given that corruption is the stated concern, IR is
  currently the single most exposed stream in the entire system**, and it is the
  stream carrying facial expression through the dark NVHA segments (§5). An
  `/camera/ir/compressed` topic would close the gap.
- **The two copies do not contain the same frames** (§6), so a fallback from one to
  the other is not frame-for-frame.

Cheap mitigation for the MP4 fragility itself, if wanted later: **write the MP4 in
timed segments** (a new file every N minutes) so a corruption costs one segment
instead of a session. Alternative structure worth noting but *not* adopted: treat
the in-bag JPEGs as the only recording and render the MP4 afterwards as a derived,
regenerable artefact — one source of truth, alignment solved for free (§6), no
dual-write at the critical moment.

#### 4. Depth is captured, transported, and thrown away

`enable_depth` defaults to `true`; depth streams at 848×480 @ 30 and rs_bridge
relays it to `/realsense/depth/image_rect_raw`. **Neither the driver topic nor the
relay is in `BAG_TOPICS`** — both are commented out. There is no depth MP4. The only
consumer is `_depth_heartbeat_cb`, which ticks the health counter and nothing else.

So depth costs USB bandwidth (a real constraint, shared with a 60 FPS colour stream
and an IR stream), ROS bandwidth and relay CPU, and produces nothing. **Either record
it or disable it** — and disabling it also permits §5.

#### 5. The IR projector is on, and it speckles the IR video

`depth_module.emitter_enabled: 1`. The D435's emitter projects an infrared dot
pattern for stereo depth, and **`infra1` is the left IR camera — it sees the dots.**
So the IR recording of the participant's face carries a projected speckle pattern.

Why that matters here: IR's purpose is seeing the face when visible light is
insufficient, and **NVHA deliberately goes pitch dark** — the segment containing the
startle collision. If the room dims with the scenario, IR is what carries facial
expression through the single most valuable moment in the study.

**Depth is not recorded, so the emitter serves no purpose. Turning it off yields
clean IR at zero cost.**

Two further IR issues in `recorder.py::write_ir_frame`:

```python
arr = (arr >> 8).astype(np.uint8)                  # mono16 → drops the low 8 bits
frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
self._ir_video_writer = cv2.VideoWriter(..., isColor=True)
```

The bit shift discards half the dynamic range of a 16-bit sensor — precisely the
range wanted in low light. And a grayscale frame is expanded to three identical
channels and encoded as colour: waste rather than damage (it compresses well), but
waste on the largest data stream in the project.

#### 6. Frame alignment — the documented mechanism does not exist

`docs/README.md` states that every RGB frame written to MP4 emits a `/camera/sync`
message carrying `{frame_number, ros_timestamp}` into the bag, and calls this *"the
master alignment between video and bag."*

**It is not implemented.** The publisher is declared at `ros/node.py:132` and never
published to; in `rs_bridge_node.py` the equivalent is commented out (lines 135–136).
The only other references are the `BAG_TOPICS` entry, a docstring, and a check in
`recorder.py` that explicitly *excludes* it. The topic is recorded and carries zero
messages.

Consequence: **the MP4 files contain no timing information at all** — no per-frame
timestamps, nothing tying frame N to a clock. Only the FPS in the file header.

And that FPS is an estimate, taken from frames that are then thrown away:

```python
if not self._video_fps_locked:
    self._rgb_timestamps.append(now)
    if len(self._rgb_timestamps) >= 30:
        measured_fps = 1.0 / (sum(dts) / len(dts))
        self._video_writer = cv2.VideoWriter(self._video_path, fourcc, measured_fps, (848, 480))
        self._video_fps_locked = True
    return                      # ← these 30 frames are never written
```

So MP4 frame 0 is about the 31st frame of the session, at an unknown offset (~0.5 s
at 60 FPS), and the declared rate comes from half a second of measurement. Drift has
nothing to correct against. IR is measured and locked separately, so **RGB and IR MP4s
start at different frames and may carry different declared rates.**

**What alignment data does exist:** rs_bridge's compressed publisher preserves the
driver's capture timestamp and adds a frame counter —

```python
compressed.header = msg.header                                   # capture timestamp
compressed.header.frame_id = f"camera_optical_frame:{self._frame_counter}"
```

That is per-frame, in the bag, with a real timestamp *and* an index — strictly better
than `/camera/sync` would have been. But the counter counts frames seen by
`rs_bridge`, not frames written to the MP4, and **nothing bridges the two sets.**

Fix, in order of preference: (a) emit one small message per frame *actually written*
by `write_video_frame`/`write_ir_frame` — frame index + timestamp, which is what
`/camera/sync` was for; or (b) rely on the JPEG headers and treat the MP4 as a
viewing convenience only.

#### 7. Silent failure in the MP4 writer

`recorder.start()` sets `_video_path` and resets the FPS-lock state **only if
`camera_active`**, where `camera_active` is derived from which `BAG_TOPICS` have
publishers — effectively `/camera/color/compressed`. But the MP4 is written from
`/camera/realsense2_camera/color/image_raw`, a *different* topic subscribed by
`SensorMonitorNode`.

So if the driver is running but `rs_bridge` is not, `camera_active` is `False`,
`_video_path` is never set, and `_video_fps_locked` retains its value from the
previous session — after which `write_video_frame` finds the lock already set and
`_video_writer` is `None`, and **silently writes nothing**. No error, no log line.
Compounding it, `recording_files` in the session log only ever lists `".mcap (bag)"`
regardless of what is actually being written.

#### 8. MediaPipe — active, but its frame-rate assumption breaks two outputs

**Inference is live.** The `# ── MEDIAPIPE: re-enable — load face landmarker model ──`
line is a section *header*, not a comment-out; `face_landmarker` is created and
`_process_frame` runs it. Only the CSV logging and a `VideoWriter` are commented out.
**The module docstring claiming inference is disabled is stale.**

Subscribes to `camera_topic` (default `/camera/realsense2_camera/color/image_raw`;
the docstring says `/camera/image_raw` — also stale). Publishes `/ear_mar`
(`drowsiness_detection_msg/EarMarValue`: `ear_value`, `perclos`, `blink_freq`,
`face_detected`) and `/camera/mediapipe_annotated`.

Frames are dropped hard by design — `Queue(maxsize=2)` plus a worker loop that
discards all but the newest frame. Sensible for a preview. But `camera_fps: 60.0` is
then used as if it were the *processed* rate:

```python
self.history_length = int(self.target_fps * 60)             # intended: 60 s of history
blink_freq = calculate_blink_frequency(..., fps=self.target_fps)
```

CPU landmarking at 848×480 realistically manages 10–25 FPS, not 60. Therefore:

- **`blink_freq` is wrong by that ratio** — the frames-to-minutes divisor is ~4× too
  large, so blink rate is underestimated roughly fourfold.
- **`perclos` uses the wrong window** — 3600 samples was meant to be 60 s; at 15 FPS
  it is four minutes.

Both are fixed by measuring the achieved rate instead of trusting the parameter.

**And the timestamps are wrong for cross-modal use.** `_image_callback` queues only
the image, discarding `msg.header`, so `/ear_mar` is stamped with
`self.get_clock().now()` at the *end* of processing — capture time replaced by
processing time, lagging by queue delay plus inference. The blink mask proposed for
corrugator EMG and for EEG artefact rejection needs capture time; passing the
original header through fixes it.

Everything MediaPipe produces is **regenerable from the MP4 offline**, where a better
model can run on every frame instead of a CPU model on a third of them. So `/ear_mar`
is a live-monitoring convenience, not primary data — which argues for fixing its
timestamps rather than trusting its values.

#### 9. The health card cannot report a camera fault

`update_sensor(name, channel)` uses `channel` only to touch
`channel_stats[channel]`; the rate counter `_msg_timestamps[name]` is **shared**
(`sensor_data.py:227`). `update_sensor("camera", …)` is called from four callbacks:
RGB ~60 (node.py:358), Depth ~30 (:374), Infra ~30 (:377), and **`/ear_mar` with no
channel argument at all** ~15–60 (:402).

Against `expected_rate: 60.0` that sums to ~150–180 Hz → 250–300% → permanently
"Good". **And it still reads "Good" if the RGB stream dies**, because the other three
keep flowing. Fix by giving each sub-stream its own rate counter, or by counting only
RGB toward the camera rate.

Also: the MJPEG dashboard feed (`/video_feed?type=rgb|infra`) is watcher-gated
(`increment_watchers`/`decrement_watchers`) and capped at 30 FPS
(`_web_fps_cap = 1/30`), so nobody watching means no encode cost. That part is well
built.

#### Known issues

1. **`/camera/sync` is declared, bagged, and never published** — the documented master
   alignment key does not exist (§6).
2. **MP4s have no timestamps, drop their first ~30 frames, and bake in an estimated
   FPS** (§6). RGB and IR start at different frames.
3. **IR has no redundant copy** and no frame index — the most exposed stream given the
   stated corruption concern (§3).
4. **~5 GB/bag of JPEG duplicating the MP4** (§3) — accepted, but measure it.
5. **Depth captured and discarded** (§4).
6. **IR emitter on, speckling the IR image, for no benefit** (§5).
7. **IR `mono16 >> 8`** discards half the dynamic range; grayscale written as colour (§5).
8. **Silent MP4-writer failure** when `camera_active` is false (§7).
9. **`blink_freq` and `perclos` computed with the nominal rather than achieved frame
   rate** (§8).
10. **`/ear_mar` stamped with processing time, not capture time** (§8).
11. **Camera health card sums four streams into one counter and can never fail** (§9).
12. **`rs_bridge_node` is launched despite two comments and the README saying it is
    disabled** (§1); its docstring describes a synchroniser it does not use.

#### Agreed / decided

- **Keep both the MP4 and the in-bag JPEG sequence** (owner). Rationale and
  consequences in §3.
- **Add an IR compressed topic** so IR has redundancy and a frame index.
- **Emit a per-written-frame sync message** (frame index + timestamp) from
  `write_video_frame` / `write_ir_frame`, or align via the JPEG headers instead (§6).
- **Turn the emitter off** and **disable depth**, or record depth if it is wanted.
- **Stop discarding the low byte of IR**; write IR as grayscale.
- **Fix `blink_freq` / `perclos`** to use the achieved frame rate, and **pass the
  original header through** so `/ear_mar` carries capture time.
- **Give each camera sub-stream its own rate counter**, and correct `expected_rate`.
- **Fix the stale comments and docs**: rs_bridge launch state, its docstring,
  mediapipe's docstring, the README's `/camera/sync` claim and "bridge disabled" note.

#### Recommendations pending test

- **Measure the real JPEG topic size** in the dry run before sizing storage.
- **Consider segmented MP4 writing** (new file every N minutes) so corruption costs
  one segment, not a session.
- **Establish whether the room is darkened** during the dark scenarios — it determines
  how much weight IR carries and therefore how urgent the emitter change is.
- **Log a per-session capture summary**: frames received, frames written, achieved FPS
  per stream — currently `recording_files` only ever says `.mcap (bag)`.

#### Tentative export metrics (per 1-minute row, per bag)

**Validity:**

| Column | What it is | Flag when |
|---|---|---|
| `fps_rgb`, `fps_ir` | Achieved rate **per stream** — needs the counter fix | < 90% of nominal |
| `frames_written` vs `frames_received` | Per stream; exposes the drop path | mismatch > 1% |
| `dropped_frames` | | > 1% |
| `face_detected_pct` | From `/ear_mar` — is the participant's face even in frame? | < 90% |
| `mean_luminance` | Per frame, averaged. **Also the pupil covariate** for eye tracking | — |
| `over_exposed_pct`, `under_exposed_pct` | Auto-exposure is on and the scenarios change lighting hard | > 5% |
| `sync_coverage` | Fraction of written frames with a usable timestamp — 0% today | < 100% |

**Science:** `ear`, `perclos`, `blink_freq` from `/ear_mar` once the rate bugs are
fixed, plus **`blink_rate` cross-checked against Tobii's validity-derived blink
rate** — two independent estimates of the same quantity from different sensors, a
strong mutual quality check and free.

**Per bag:** stream profiles actually negotiated, emitter state, achieved FPS per
stream, MP4 declared FPS vs achieved, first-written-frame offset, total bytes per
stream.

**Deliberately not in the export:** anything per-frame. Facial metrics are
regenerated offline from the MP4/JPEGs with a better model.

---

### Eye tracking — Tobii

Status: **CLOSED for now** — code traced. **No recordings exist**, so everything
here is from code, not measurement. One decision here is
**time-critical**: gaze data that is not captured cannot be reconstructed later.

#### 0. Hardware reality

- Tobii **Spark** (`frame_id = "tobii_spark"`), screen-mounted.
- `[UNVERIFIED]` sample rate. `SENSOR_CONFIG` declares **120 Hz**; the Spark is to
  my knowledge a **60 Hz** tracker. The node logs `self.tracker.model` at startup,
  so one run settles it. This sets the coverage baseline — see Known issues.
- Screen-mounted trackers have a limited head-movement box (typically ~35 × 30 ×
  20 cm), which matters in a driving rig — see the confound note below.

#### 1. Connection — the only Linux-native physiological sensor

`sensor_receiving_wsl/ros2_ws/src/tobii_receiver/tobii_receiver/receiver_node.py`
talks to the tracker **directly** via the `tobii_research` SDK. No Windows hop, no
TCP, no JSON. That was deliberate — commit `ec16160`, *"Removed WSL requirements for
tobii receiver and added native linux support"*.

`tr.find_all_eyetrackers()` → `trackers[0]`, and `RuntimeError` if none found, so a
missing tracker **fails loudly**. The error text mentions `avahi-daemon`: Tobii
trackers are discovered over mDNS even when USB-attached, so **avahi-daemon must be
running or the tracker is invisible**. Undocumented operational prerequisite.

`tobii_research` is a pip dependency (installed by `install.sh`), not declared in
`package.xml` — expected for a non-rosdep package, but worth knowing.

#### 2. Threading model

The SDK callback runs on the SDK's own thread and does nothing but
`self._queue.put_nowait(gaze_data)`. A ROS timer at **100 Hz**
(`create_timer(0.01, ...)`) drains the queue and publishes. Sensible separation —
the SDK thread never blocks on ROS. The queue is **unbounded** with `put_nowait`, so
there is no backpressure signal and memory grows silently if the executor stalls.

#### 3. What one message contains

`tobii_msgs/PupilData.msg` as audited (**superseded 2026-08-06** — gaze point, gaze
origin and both hardware timestamps have since been added; see *Agreed* below):

```
std_msgs/Header header
float64 left_diameter
float64 right_diameter
int32   left_validity
int32   right_validity
```

Diameters in **mm**. Validity 1 = valid. **Invalid samples are written as `0.0`,
not NaN** (line 64: `float(left) if lval == 1 else 0.0`), so every blink puts a
0.0 mm pupil in the bag. The interface filters it
(`msg.left_diameter if msg.left_diameter > 0 else None`); the bag does not. Same
trap as EDA's `-1000` sentinel — recoverable via the validity fields, but only if
remembered.

#### 4. What arrives and is thrown away — the main finding

The node subscribes to `tr.EYETRACKER_GAZE_DATA` with `as_dictionary=True`. That
dictionary carries ~20 fields. The code reads **four**.

Discarded, per eye:

| Field | What it is |
|---|---|
| `gaze_point_on_display_area` | **Where on the screen they looked** (x, y normalised) |
| `gaze_point_in_user_coordinate_system` | The same in 3D mm |
| `gaze_point_validity` | Separate from pupil validity — distinguishes lost tracking from a closed eye |
| `gaze_origin_in_user_coordinate_system` | **Where the eye is in space** — i.e. head position |
| `gaze_origin_in_trackbox_coordinate_system` | Head position normalised to the track box |
| `gaze_origin_validity` | |

Plus, once per sample: **`device_time_stamp`** and **`system_time_stamp`**, both in
microseconds.

What gaze would answer in *these* scenarios specifically:

- **PVLA** — did the participant actually look at the calming billboards? That is the
  entire priming mechanism for that quadrant, currently unverifiable.
- **PVHA_05** — did they see the coins they were meant to collect?
- **PVHA_02/03** — road or gamified speedometer?
- **NVHA_01/02** — did they see the roadblock before the forced takeover, or was it a
  genuine surprise?
- **NVHA_03** — where were they looking at the moment of the collision?
- Any segment — **gaze on HMI vs gaze on road**, the standard distraction measure.

And directly relevant to the arousal axis: **horizontal gaze dispersion**. Under high
workload and stress, gaze concentrates toward road centre. This is a well-validated
arousal/workload index in driving research, computed purely from gaze position, and
arguably a stronger arousal measure than pupil diameter (see §7).

Cross-sensor payoff: `gaze_origin` gives **head position in 3D at the tracker rate**
— which is exactly the head-motion regressor the EEG section needs for artefact
rejection, free, from a sensor already running.

#### 5. Timestamps — Tobii's own are discarded

```python
msg.header.stamp = self.get_clock().now().to_msg()   # line 62
```

Each message is stamped with ROS time at the moment the **timer drained the queue**,
not when the eye was measured. Timestamps are therefore quantised to the 10 ms timer
and true inter-sample spacing is lost. Tolerable for pupillometry (responses unfold
over hundreds of ms); **not** tolerable for fixations and saccades if gaze is added.

Worth emphasising: **`system_time_stamp` is already on the Linux recording machine's
clock at microsecond precision.** Using it makes eye tracking the one sensor with no
clock-alignment problem at all — no device→host fit, no NTP dependency, nothing.
One-line change.

#### 6. Bag, volume, and interface

Topic `/sensors/tobii/pupillometry`, **typed message** — the only physiological
sensor that is not JSON-in-String.

| Config | Per 30-min bag |
|---|---|
| Current (4 fields) @ 60 Hz | **~9 MB** |
| With full gaze dictionary @ 60 Hz | **~22 MB** |

Both trivial. For scale, EEG Flex is ~290 MB per bag. **Thirteen extra megabytes
buys the richest behavioural signal in the study** — the best value-per-byte change
anywhere in this pipeline.

Interface: `_tobii_pupil_cb` → `update_sensor("eye_tracking")` +
`append_pupil(left, right)` into two `maxlen=360` deques (6 s at 60 Hz), drawn as a
dual-line chart. `None` is allowed for blinks, so the chart gaps correctly.

#### Existing offline processing

**None.**

#### 7. The luminance confound — the biggest scientific problem here

Pupil diameter responds to three things in wildly unequal measure:

1. **Scene brightness** — dominant, several mm of range
2. **Cognitive load / arousal** — the wanted effect, ~0.1–0.5 mm
3. Focus distance — smaller still

The light effect is roughly **ten times larger** than the arousal effect. And the
scenarios change lighting deliberately, as part of the manipulation:

- BASELINE — ClearNoon
- NVHA — documented weather arc: dusk grey → rain and blue-purple twilight →
  **pitch dark plus fog**, ramped
- **NVHA_03 — a dark underpass, which is where the startle collision happens**
- PVLA — its own weather progression

So screen brightness varies **systematically with the condition being manipulated**.
Pupils will dilate hugely in NVHA_03 and almost all of it will be the darkness, not
the fear. Comparing raw pupil diameter across quadrants measures the lighting design.

Same structural pattern as the EDA grip and EMG speech confounds, but more severe —
here the artefact is an order of magnitude larger than the signal.

**The fix uses data already available: every frame is rendered, so mean frame
luminance can be computed and used as a covariate.** Without it, pupil diameter
across quadrants is not interpretable. Supporting measures: compare only across
lighting-matched segments, and prefer **phasic** responses (fast, event-locked) over
tonic diameter — though a tunnel entrance is also a fast change, so that only partly
helps.

#### 8. Head movement is a condition-dependent dropout

Participants move more during the NVHA startle and any mirror checking, so
**tracking loss will be higher in the high-arousal segments** — artefact tracking the
manipulation, a third time. Track-box occupancy is the metric that would quantify it,
and it comes from `gaze_origin` — **currently discarded, so the data loss cannot
presently be measured.** Another argument for §4.

#### Known issues

1. **Gaze, gaze origin and both hardware timestamps are discarded** (§4, §5). The
   only irreversible item in this section.
2. **Invalid samples become `0.0` mm** rather than NaN.
3. **`expected_rate: 120.0`** against a probable 60 Hz tracker. Unlike the camera
   card there is **no double-counting path** here — `update_sensor("eye_tracking")`
   is called from exactly one place (node.py:396), one topic, no channel argument.
   So if the tracker is 60 Hz the card computes ~50%, which falls in the "≥40% =
   Fair" tier: **the eye-tracking card would permanently read "Fair" even with
   flawless data.**
4. **No calibration procedure anywhere.** Pupil diameter is model-based and largely
   calibration-independent, so current data is fine — but gaze accuracy requires
   per-participant calibration (`ScreenBasedCalibration` in the SDK), and the
   calibration result should be recorded since it bounds everything downstream.
5. **Known Issue #3 in `docs/README.md` is stale.** It describes "no reconnection
   logic. If the Windows bridge is down at startup or the TCP connection drops
   mid-session…" — but the current node has **no TCP connection at all**. The
   underlying worry still holds in a different form: the SDK subscription is
   established once on a daemon thread, so if the tracker drops off USB the node
   stays alive and silently stops publishing. Rewrite rather than close.
6. **The Windows bridge is orphaned.** `sensor_streaming_windows/tobii_spark_bridge.py`
   uses different key names (`left_dia`/`right_dia`/`left_val`/`right_val`), carries
   **no timestamp at all**, acts as a TCP *server* on port 65432 (opposite direction
   from every other sensor), and **nothing in the repo consumes port 65432** —
   verified by grep. It is dead code, and `docs/README.md` still shows it in the
   architecture diagram as a live path. Delete or clearly mark legacy.
7. **Unbounded queue** with `put_nowait` — no backpressure, silent memory growth.
8. **`sensor_id: "Tobii Pro"`** is generic; the real model is known at runtime
   (`self.tracker.model`) and logged but never recorded.

#### Agreed — pending implementation

Owner agreed to all of the following. The first is the only one that cannot be done
after the dry run.

- ~~**Capture the full gaze dictionary**~~ — **DONE (2026-08-06).** `PupilData.msg`
  extended in place (one message = one sample; no second topic, so gaze and pupil
  cannot desync) with gaze point on display area, gaze point in UCS, gaze origin in
  UCS, the two independent validity flags per eye, and both hardware timestamps.
  Copied straight from the dictionary already being received. Verified by feeding
  synthetic samples through the real node into an MCAP bag and reading them back:
  60/60 samples captured, gaze present, NaN preserved on invalid samples.
  **Track-box coordinates could not be captured** — Tobii Pro SDK 2.1.0.1 exposes
  only `position_in_user_coordinates` + `validity` on `GazeOrigin`, and `EyeTracker`
  has no `get_track_box()`. Track-box occupancy (§8) must be derived offline from
  `gaze_origin_in_ucs` plus the Spark's documented head box.
- ~~**Use `system_time_stamp`**~~ — **DONE (2026-08-06)**, but *not* written raw into
  `header.stamp`: the SDK clock is not guaranteed to be the epoch clock (on Linux it
  is monotonic), so a raw copy would have put eye tracking decades away from every
  other topic. Instead a single offset (`arrival wall clock − system_time_stamp`) is
  measured on the first sample and applied to every subsequent one. Stamps stay on
  the ROS clock and monotonic, the 10 ms timer quantisation is gone, and true µs
  spacing is preserved (measured: 16666 µs exactly at a synthetic 60 Hz). Absolute
  alignment error is one sample-delivery latency; both raw timestamps are in the
  message, so an exact offline redo is always possible.
- **Recorder QoS override added** for `/sensors/tobii/pupillometry`
  (`keep_all`/reliable in `qos_physio.yaml`) — same fix as the Shimmer topics, since
  gaze gaps cannot be reconstructed after the fact.
- **Rate and display geometry now logged at startup** (`get_gaze_output_frequency()`,
  `get_display_area()`) — settles the 60-vs-120 Hz question below and gives the
  physical screen size needed to turn normalised gaze into visual angle.
- **Log mean frame luminance per frame** as the pupil covariate (§7).
- **Correct `expected_rate`** once the real rate is confirmed.
- **Write invalid samples as NaN**, or at minimum never consume diameter without the
  validity field.
- **Delete or mark legacy** the orphaned Windows bridge, and fix the README diagram.
- **Rewrite Known Issue #3** to describe the actual failure mode.

#### Recommendations pending test

- **Add per-participant gaze calibration** if gaze is captured, and record its
  quality metrics in session metadata.
- **Confirm avahi-daemon is running** as part of the pre-session checklist — without
  it the tracker simply isn't found.
- **Bound the queue** and log when it is dropping.
- **Measure track-box occupancy during a full drive** to find out how much data head
  movement actually costs, per condition.

#### Tentative export metrics (per 1-minute row, per bag)

**Validity:**

| Column | What it is | Flag when |
|---|---|---|
| `coverage_pct` | Samples received ÷ expected (needs the real rate) | < 95% |
| `valid_pct_left`, `valid_pct_right` | From the validity flags — the headline usability number | < 85% |
| `zero_diameter_pct` | The `0.0` substitution, tracked explicitly so it cannot silently poison an average | context |
| `blink_rate` | From validity transitions. **Cross-check against MediaPipe `blink_freq` on `/ear_mar`** — two independent estimates of the same thing; agreement is a strong quality indicator for both sensors | disagreement > 30% |
| `track_box_occupancy`, `out_of_range_pct` | **Requires `gaze_origin`** | > 10% out |
| `interocular_agreement` | Left and right diameters should track closely; divergence means one eye is mismeasured | r < 0.8 |
| `mean_luminance` | From the rendered frames — the covariate that makes everything else interpretable | — |

**Science:**

| Column | What it is |
|---|---|
| `pupil_mean_mm`, `pupil_sd_mm` | Per eye and averaged |
| `pupil_baseline_corrected` | Absolute diameter runs 2–8 mm across people and varies with age — normalise against the participant's BASELINE bag |
| `pupil_residual_after_luminance` | The arousal-relevant component, after regressing out brightness. **The number to actually trust** |
| `blink_rate`, `mean_blink_duration` | Blink rate rises with fatigue, falls under high visual load |
| *If gaze captured:* `horizontal_gaze_dispersion` | The workload/arousal index |
| *If gaze captured:* `percent_road_centre`, `gaze_on_hmi_pct` | Distraction / attention allocation |
| *If gaze captured:* `fixation_count`, `mean_fixation_duration` | |
| *If gaze captured:* event-locked — did they fixate the roadblock / billboard / coin before it mattered | Directly validates the scenario design |

**Per bag:** device model, sample rate, calibration result, `avahi_ok`, total dropout
duration, queue-drop count.

---

### Voice — Rode mic

Status: **stub**.

`audio_capture_node.py`, `sounddevice`, device keyword `"USB"`. int16, mono,
48000 Hz, chunk 4800 (0.1 s → ~10 msg/s). Topics `/audio_raw`
(`audio_capture_msg/AudioDataStamped`), `/audio_db`, `/audio_threshold`,
`/audio_calibrating`, `/audio_hw_rate`, service `/calibrate_audio`.
`/audio_raw` is **noise-gated** — samples below threshold are zeroed. A
continuous **pre-gate** raw WAV is written separately to
`data/audio/full_audio_raw_<ts>.wav`, and the session WAV comes from the
recorder. Docstring says 44100/44100; actual parameters are 48000/4800.

Open concern already flagged in `Scenarios/CLAUDE.md` §19: speaker→mic bleed
from the scenario audio into participant voice recordings needs a level check.

---

### Drowsiness metrics — MediaPipe

Status: **CLOSED — covered in full under [Camera](#camera--realsense-rgb--depth--ir) §8.**

It is a **camera-derived** stream, not an independent sensor, so it is documented
there rather than duplicated here. Summary of what matters:

- `camera_processing/mediapipe_node.py` + `utils.py`, `face_landmarker.task`,
  `num_faces=1`. Inference **is active** — the docstring saying otherwise is stale.
- Publishes `/ear_mar` (`EarMarValue`: `ear_value`, `perclos`, `blink_freq`,
  `face_detected`). `ear_threshold=0.2`, `min_consec_frames=3`.
- **`blink_freq` and `perclos` are computed with the nominal 60 FPS rather than the
  achieved rate**, so blink rate is underestimated ~4× and the PERCLOS window is ~4×
  too long.
- **`/ear_mar` is stamped with processing time, not capture time** — which breaks its
  use as a blink mask for corrugator EMG and EEG artefact rejection.
- It contributes to the camera health card's shared rate counter with **no channel
  argument**, which is part of why that card can never report a fault.
- Everything it produces is **regenerable offline from the MP4** with a better model
  on every frame. Treat it as live monitoring, not primary data.

---

### CARLA vehicle telemetry

Status: **stub**.

Two independent paths, both bagged:

- `/scenario/vehicle_status` — `std_msgs/String` JSON at 10 Hz from
  `Scenarios/common/vehicle_status_publisher.py` during `run_segment.py` runs.
- `/carla/vehicle_control` — `std_msgs/String` JSON at 50 Hz from
  `carla_wheel_control_node.py` (throttle, steer, brake, hand_brake, reverse,
  manual_gear_shift).
- `/carla/control/pause` (Bool) and `/carla/pause_events` (JSON marker with wall
  + sim time) — a CARLA data gap between paused/resumed markers means the sim
  clock was frozen, not a dropout. Any QC must respect this.

Separately, `Scenarios/common/telemetry.py` writes a **per-event CSV** outside
the bag entirely: `Scenarios/data/<quadrant>/<session_ts>/<event_id>.csv` with
columns `wall_clock_utc, sim_time_s, real_speed_kmh, displayed_speed_kmh, band,
streak_count, coin_count, ego_x, ego_y, ego_z, ego_yaw, throttle, brake, steer,
event_id, lap_number`, plus `session_summary.json`. **This is currently the only
place event boundaries are recorded in machine-readable form**, and it is not in
the bag.

---

### Labels — self-report and observer annotation

Status: **stub**.

**VAD scale.** Since 2026-10-23 every V/A/D value is continuous in
**[-1, +1]**, 2-decimal resolution, neutral **0.00**, and carries
`scale: "vad[-1,1]"` (JSON field on self-reports, `AutomatedAnnotation.scale`
on observer labels). Bags before that are on the **1–9** SAM grid (neutral 5)
with no scale field. Old data is never converted; for reference the linear
map is `new = (old − 5) / 4`. The server rejects any VAD submission without
the exact scale tag (a cached old page would otherwise post 1–9 integers that
pass a range check).

- **Participant SAM self-report** — `/participant/self_report`, `std_msgs/String`
  JSON: `section_id`, `valence`, `arousal`, `dominance` ([-1, 1], see above),
  `scale`, `picture_mode` (`original`/`alternate`), `opened_at`, `closed_at`
  (unix ms). Since 2026-10-23 also `quadrant` (server-derived: activation
  `scenario_name`, else the `section_id` prefix, else `"UNKNOWN"`),
  `carried_forward` (the sliders started at this participant's previous
  report of the same quadrant; false = started at neutral 0.00 — the first
  report of each quadrant, and after every quadrant change) and
  `valence_changed` / `arousal_changed` / `dominance_changed` (the
  participant moved that slider after activation; false + carried_forward
  = an untouched carry-forward, not necessarily a deliberate repeat).
  Submitted from the unlisted `/self-report` page, operator can force it via
  `/api/activate_self_report`.
- **Observer annotation** — `/dashboard/automated_annotation`
  (`emotion_msgs/AutomatedAnnotation`: valence, arousal, dominance,
  drowsiness_level, distracted, observer_id, submit_type, window_id,
  stamp_unix, scale). The server's 60 s window rollover
  (`WINDOW_DURATION`) emits exactly one `auto` label per live observer from
  the state their dashboard last streamed; `/submit_vad` emits `manual`.
  There are no fabricated defaults: an observer who never posted in a window
  is not emitted at all, and the 0.00 neutral fallback is unreachable for a
  validated payload. Plus `/dashboard/observation` (free-text comments + tags).

`section_id` is the closest thing to a segment label in the bag today.

---

## Cross-cutting issues found

Recorded here so the dry run can watch for them. Roughly in order of how much
damage they can do.

1. **Silent TCP death (all Windows-tethered sensors).** Sender disables TCP on
   any failure and keeps writing its local file. No indicator anywhere. Could
   cost a whole participant.
   **Fixed for the Emotiv sender (both streams) 2026-08-20:** `TcpStreamer`
   auto-reconnects (1.5 s socket timeout, 2 s retry) and replays from a
   byte-capped drop-oldest buffer — 100 MiB EEG ≈ 10.7 min of receiver outage
   at the measured 640 B × 256 Hz; 8 MiB Quality ≈ 2.4 h at 472 B × 2 Hz —
   with drops counted and every state change logged loudly. The sender's
   pre-existing per-stream JSONL backup (written *before* the TCP send,
   `sensor_streaming_windows/Emotiv/logs/`, gitignored) remains the ground
   truth, so the RAM buffer is a second net, not the only one. Counters are
   queue-level, not delivery-level: on a silent peer death the kernel send
   buffer (~64–256 KiB, ≈1 sample on a LAN kill measured on loopback) is lost
   uncounted — recoverable from the backup file. The `emotiv_eeg_bridge`
   receivers were verified to re-accept after client loss; their two edge-case
   defects (half-open peer wedging the accept slot forever; fatal non-timeout
   `accept()` errors) are fixed alongside in `_receiver.py`.
   **Fixed for all three Shimmer C# senders 2026-08-21:** same design, as a
   shared `TcpStreamer.cs` (`sensor_streaming_windows/Shimmer/Shared/`) linked
   into ShimmerEcgTcp/ShimmerEdaTcp/ShimmerEmgTcp — a background writer thread
   owns the socket (the Shimmer callback only enqueues, so a stalled receiver
   can no longer block packet dispatch), byte-capped drop-oldest replay
   (ECG 100 MiB / EMG 150 MiB / EDA 8 MiB ≈ 17 min each at their measured
   ~400/304/245 B lines at 256/512/32 Hz), 1.5 s connect/send timeouts, 2 s
   retry, TCP keepalive. The first connect also happens on the writer thread,
   so sender/receiver start order no longer matters, and ENTER drains ≤ 2 s.
   The `./out` JSONL files remain the ground truth. With this, every active
   Windows sender (Shimmer ×3, Emotiv) is covered.
2. **`SENSOR_LAUNCH_CMD` is wrong for ECG, EDA and EMG.** `"ecg"` launches the
2. **`SENSOR_LAUNCH_CMD` is wrong for ECG, EDA and EMG.** The three
   `shimmer_*_pub` nodes exist, are registered as console scripts, and are never
   launched from the UI.
3. **`recorder.py` pipes `ros2 bag record` to `subprocess.PIPE` and never reads
   it.** If the subprocess writes more than the ~64 KB pipe buffer over a 30 min
   recording it blocks forever and recording stalls. `launcher.py` has an
   explicit comment about avoiding exactly this and uses log files instead;
   `recorder.py` repeats the mistake.
4. **`recorder.py::stop()` has an unreachable tail.** After `self._process = None`
   the next check is `if self._process is None … return {"status":"error"}`, so a
   normal stop always takes the error branch and `window_manager.stop()` never
   runs via that path. Files are released before this point, so data is safe, but
   the annotation-window timer is left running.
5. **No segment boundaries in the bag.** `run_segment.py` prints
   `[runner] event_started <id>` to stdout only. Partly mitigated by per-quadrant
   bags, but within-bag event boundaries still have to be reconstructed from
   `section_id` submissions or the CARLA-side CSVs.
6. **No recording metadata in the bag** — sample rates, gains, register configs,
   electrode placement, which EEG device, which leads. All inferred downstream.
7. **`expected_rate` wrong for ECG (250 vs 256) and EDA (4 vs 128).** The EDA case
   is worse than cosmetic: 128/4 = 3200%, so the EDA health card can never read
   anything but "Good", including when the electrode is off.
7b. **Live buffers sized from wrong assumed rates.** `live_eda` is `maxlen=12`
   for an assumed 4 Hz, so at the real 128 Hz the operator's EDA chart shows
   **94 ms** of signal. `live_ecg`/`live_emg` at `maxlen=750` assume 250 Hz
   against an actual 256 — harmless (2.93 s instead of 3 s).
7c. **Sensor cards report arrival rate only.** "Good" means packets are flowing,
   not that the signal is usable. A detached ECG electrode and a range-pinned EDA
   both score "Good". Both sensors have a hardware-level validity signal available
   (ECG lead-off bits, EDA active-range decode) that should drive the card instead.
8. **Windows `.jsonl` backups are not named per participant/session** and are not
   part of any collection procedure.
9. **Unparseable lines silently dropped, uncounted**, in every `phys_tcp_bridge`
   receiver.
10. **`analytics.py` on `origin/interface-aryan-data_analytics`** lists
    `/shimmer/ecg` in `_NUMERIC_TOPICS` but extracts numbers by walking ROS
    message *slots* — for `std_msgs/String` the only slot is `data`, a string, so
    it silently yields **zero** ECG points. Confirmed by the owner to be a
    placeholder written for exactly this purpose: **free to overwrite, modify, or
    replace.**
11. **`WriteEXGRate` / `WriteEXGGain` are overwritten by `WriteEXGConfigurations`
    in BOTH the ECG and EMG senders.** The rate lives in CONFIG1 and the gain in
    CH1SET/CH2SET, and `WriteEXGConfigurations` writes all ten register bytes
    afterwards — so the explicit calls are dead code and the effective settings are
    whatever the API defaults contain. ECG lines 162–171, EMG lines 118–126.
    `[UNVERIFIED]` but it is the plain reading of the call order. Fix by building
    the register bytes explicitly, or by moving the setters after the
    configuration write.
12. **`SENSOR_CONFIG` channel lists are wrong for EMG** (declares 3 channels for a
    2-channel device) **and EDA** (declares SCL/SCR/Raw for a device that sends
    raw/kΩ/µS).
13. **EMG channel 2 is never displayed.** `_shimmer_emg_cb` feeds only
    `emg_ch1_cal` to the live buffer — but a two-muscle valence design needs both
    channels visible to the operator.
14. **`/emotiv/channel_status` is in `BAG_TOPICS` and nothing publishes it.**
    `ros2 bag record` is asked for a topic that never exists.
15. **`update_eeg_channels()` in `sensor_data.py:268` is dead code** — never called
    from anywhere; its impedance thresholds are unreachable.
16. **Measured evidence that NTP slews the Windows clock mid-session.** Over one
    57-minute EEG recording the Windows wall clock lost **97 ms** relative to two
    independent device-side clocks that agreed with each other to 1.4 ms. This is
    why `host_unix_ts` must never be the primary timebase, and why NTP state has to
    be captured per session.
17. *(Now documented in full under [Camera](#camera--realsense-rgb--depth--ir) §9.)*
    **The camera health card double-counts its own rate — four times over.**
    `update_sensor(name, channel)` only uses `channel` to touch
    `channel_stats[channel]`; the **rate counter `_msg_timestamps[name]` is shared
    across every channel** (`sensor_data.py:227`). And `update_sensor("camera", …)`
    is called from **four** callbacks: RGB (~60 Hz, node.py:358), Depth (~30,
    :374), Infra (~30, :377), **and `/ear_mar` with no channel argument at all
    (~60, :402)**. So the camera card measures ~180 Hz against
    `expected_rate: 60.0` → 300% → permanently "Good". Worse: **if the RGB stream
    dies but depth, infra and `/ear_mar` keep flowing, the card still reads
    "Good".** Fix by giving each sub-stream its own rate counter, or by counting
    only RGB toward the camera rate. Detail belongs in the Camera section when it
    is written.
18. **The receiver loop clumps bag timestamps** (`phys_tcp_bridge` and
    `emotiv_eeg_bridge` alike).
19. **Sentinel values for invalid samples differ per sensor and none are NaN.**
    EDA writes `-1000` kΩ / `-1.0` µS, eye tracking writes `0.0` mm. Both look
    like legal numbers and both poison any average taken without first filtering
    on the accompanying validity/flag field. Standardise on NaN, or at minimum
    document it per sensor.
20. **Orphaned code presented as live in the docs.** `tobii_spark_bridge.py`
    (port 65432) is consumed by nothing, yet `docs/README.md`'s architecture
    diagram shows it as an active path.
    `spin_once(timeout_sec=0.1)` with nothing to service blocks the full 100 ms,
    then one `recv(65536)` pulls up to ~190 ECG lines that all get published
    back-to-back. Bag receive time is therefore useless as a per-sample clock for
    these sensors — see [§Synchronisation strategy](#synchronisation-strategy).
    Not worth fixing if `host_ts_ms` is the anchor, but it must be documented so
    nobody later "improves" alignment by switching to bag time.

---

## Dry-run checklist

Record one full session with the **current** bagging, unchanged, then work
through this. The point is to replace every `[UNVERIFIED]` above with a measured
number.

**Measure per sensor:**

- [ ] Actual bytes per line / per message, and total topic size in the bag
- [ ] Actual message count vs expected (duration × nominal rate) = coverage
- [ ] Largest gap in `device_ts_ms` (Windows-tethered) or arrival time (native)
- [ ] Whether `device_ts_ms` stayed monotonic across a full-length bag (≥ 10 wraps
      for Shimmer at 30 min)
- [ ] Device↔host clock drift (ppm) and the residual scatter of the fitted line
- [ ] Whether the Windows `.jsonl` line count matches the bag message count —
      **this is the TCP-loss check**

**Before pressing record (procedural — cannot be fixed afterwards):**

- [ ] **NTP-sync Windows and Linux to the same source.** Capture
      `w32tm /query /status` and `chronyc tracking` output into session notes. An
      unsynced offset between the two machines is unrecoverable after the fact.
- [ ] **Sync taps** — three firm taps on the steering wheel at the start and end
      of every bag. Appears in mic, RGB, IR, ECG, EMG and steering telemetry
      simultaneously; the only independent check on computed alignment.
- [ ] Note electrode placement, gain, and which EEG device the participant wore.

**Verify end to end:**

- [ ] All five bags produced, named correctly, with `metadata.yaml` present
- [ ] MP4/WAV sidecars present and non-trivial in size
- [ ] `/camera/sync` frame numbers continuous, and the count matches MP4 frames
- [ ] Whether rosbag2 in this build exposes `custom_data` in `metadata.yaml`
- [ ] Whether `ros2 bag record` produced enough stdout to risk issue #3
- [ ] `exg1/2_status` bit layout, and whether lead-off detection is enabled

**EDA bench test — do this BEFORE the dry run, not during it:**

- [ ] Electrodes properly wetted on a real person's fingers, stream 2 min, confirm
      `gsr_kohm` takes many distinct values **inside** a range rather than sitting
      on a boundary
- [ ] Measure tonic level — target is **2–20 µS**. The one good existing recording
      sits at 0.348 µS, an order of magnitude low
- [ ] Count range switches per minute; if frequent, the contact needs improving
      before anything else
- [ ] Test isotonic saline vs. whatever is currently used; check for drift as it evaporates
- [ ] Test whether the GSR+ leads accept snap-on adhesive electrodes
- [ ] Test whether the finger straps fit the toes
- [ ] Watch the tonic level over 20 min after application to establish the real
      settling time for these dry electrodes

**EMG bench test — also BEFORE the dry run:**

- [ ] Run the **internal 1 Hz ±1 mV square-wave test signal** on both channels
      (EMG guide §3.3 p12, §8.1 p21) — confirms the unit itself works, no
      participant needed
- [ ] Confirm 512 Hz streams reliably over Bluetooth with `SENSOR_EXG2_24BIT`
      dropped; compare against keeping it enabled
- [ ] Verify whether `WriteEXGRate` / `WriteEXGGain` survive
      `WriteEXGConfigurations`, or are overwritten as the call order implies —
      log the register set actually in force
- [ ] Check what electrode size is in the kit; source ≤10 mm Ag/AgCl if it is the
      shipped 24/35 mm type
- [ ] MVC functional check: frown moves Ch1, smile moves Ch2 — if not, placement is wrong
- [ ] Compare mastoid vs. wrist reference on the 50 Hz metric before committing

**EEG bench test — also BEFORE the dry run:**

- [ ] Pads properly wetted on a real head, stream 2 min, and confirm **quality ≥ 3
      on at least 12 of 14 electrodes** (or 28 of 32 for Flex). 100% of the only
      existing recording fails this — it is the gate everything else depends on
- [ ] Confirm the spectrum **falls** with frequency (1–4 Hz above 30–45 Hz) and that
      occipital alpha is visible. This is the independent check on Emotiv's own
      quality metric
- [ ] Verify the EEG **Quality** checkbox is ticked in EmotivPRO — without it the
      EEG still streams and the only usability signal silently disappears
- [ ] Pin the sampling rate for both devices (recommend 128 Hz) and update
      `SENSOR_CONFIG` to match
- [ ] Check whether EmotivPRO applies a high-pass to the LSL outlet, and whether it
      can be disabled
- [ ] Time how long the pads hold contact, to set the re-wetting interval
- [ ] Note the EmotivPRO version

**Eye tracking — BEFORE the dry run (code change, not just a check):**

- [ ] **Capture the full gaze dictionary.** Gaze not recorded is gone forever; this
      is the only irreversible item on the whole checklist
- [ ] Switch `header.stamp` to Tobii's `system_time_stamp`
- [ ] Confirm the tracker model and real sample rate (the node already logs it), and
      correct `expected_rate` — at 120 vs a probable 60 the card reads "Fair" forever
- [ ] Confirm `avahi-daemon` is running, or the tracker is simply not found
- [ ] Start logging mean frame luminance, without which pupil diameter across
      quadrants measures the weather settings
- [ ] Add gaze calibration if gaze is captured, and record its quality

**Camera — BEFORE the dry run (code changes):**

- [ ] **Emit a sync message per frame actually written** to MP4 (index + timestamp).
      Without it the video cannot be aligned to anything
- [ ] **Add an IR compressed topic** — IR currently has no redundant copy and no
      frame index, in the format the owner distrusts
- [ ] Turn the **emitter off** and **disable depth** (or record depth if wanted)
- [ ] Stop discarding the low byte of IR; write IR as grayscale not colour
- [ ] Fix `blink_freq` / `perclos` to use the achieved frame rate, and pass the
      original header through so `/ear_mar` carries capture time
- [ ] Give each camera sub-stream its own rate counter

**Camera — measure during the dry run:**

- [ ] **Actual size of `/camera/color/compressed`** — the ~5 GB/bag figure is
      arithmetic, and storage procurement depends on it
- [ ] Achieved FPS per stream vs the 60/30/30 nominal
- [ ] MediaPipe's real processed frame rate
- [ ] Whether RGB and IR MP4s ended up with different declared FPS and start offsets

**Sanity-check the science:**

- [ ] ECG: R-peaks detectable across all segments; which lead was best; agreement
      between leads
- [ ] 50 Hz mains interference level with the full rig powered (wheel, screens,
      PSUs) — measured on the **unfiltered** signal
- [ ] Whether artefact bursts line up with high steering activity
- [ ] EDA: whether detected responses cluster in the manual (high-grip) segments
      relative to the automated ones — the placement confound, measured

---

## Post-dry-run decisions

Options priced out in advance so the decision is quick once we have the
measurements.

### Reducing bag size

**Running totals per 30-min bag**, so the size conversation has a denominator.
**Video dominates completely** — everything below the divider is a rounding error
against the two entries above it:

| Topic | Per 30-min bag | Basis |
|---|---|---|
| **`/camera/color/compressed` (JPEG in MCAP)** | **~5 GB** | projected |
| **Camera MP4 sidecars (RGB + IR)** | **~1.5–3.5 GB** | projected |
| — | — | — |
| Shimmer ECG @ 256 Hz | ~160 MB | projected |
| **Emotiv EEG — Flex, 32 ch @ 256 Hz** | **~290 MB** | projected |
| Emotiv EEG — Flex, 32 ch @ 128 Hz | ~145 MB | projected |
| Shimmer EMG @ 512 Hz | ~230 MB | projected |
| Emotiv EEG — EPOC, 14 ch @ 128 Hz | ~87 MB | **measured** |
| Shimmer EDA @ 128 Hz | ~47 MB | **measured** |
| Tobii — with full gaze @ 60 Hz | ~22 MB | projected |
| Tobii — pupil only @ 60 Hz | ~9 MB | projected |

→ **~7–8 GB per bag, ~35–40 GB per participant, ~1–1.2 TB for 30 participants.**
That is a procurement question, not a tuning question. The physiological topics are
pure waste (repeated key names, fabricated float precision) and worth fixing on
principle, but they are not what fills the disk.

**Shimmer EDA is not a size problem** — 1.56 MB/min measured, ~47 MB per 30 min
bag. The only worthwhile change is dropping the redundant `gsr_usiemens` field
(~30% of each line) and rounding what remains. Keep the device at 128 Hz despite
the oversampling: averaging afterwards buys noise reduction for free.

Estimates for Shimmer ECG (~160 MB per 30 min bag as it stands):

| # | Change | Effort | Saving | Notes |
|---|---|---|---|---|
| 1 | **zstd compression in the MCAP storage config** | None — a YAML flag | **8–15×** → ~10–20 MB | Lossless. Key names repeat endlessly, so this text compresses extremely well. `[UNVERIFIED]` exact config syntax for this rosbag2 version |
| 2 | **Round floats in the sender** — `_cal` to 4 dp, timestamps to 3 dp | One format string | ~12% | 4 dp = 0.1 µV, finer than the hardware LSB |
| 3 | **Drop `_raw` fields** | Small | ~21% | Only safe if gain + reference get recorded in session metadata |
| 4 | **Drop the unused Vx-RL lead** | Small | ~17% | Costs the cross-lead agreement check |
| 5 | **Batch N samples per packet** (array batches) | Sender + receiver + all consumers | **~16×** → ~10 MB | Adds ~250 ms live latency at 64-sample batches. Include first/last `device_ts_ms` + `n` per batch so drops stay detectable |
| 6 | **Binary message type** instead of JSON-in-String | Custom msg defs, breaks the pipeline-wide convention | ~30× | The endpoint if 1–5 are not enough |

Recommended order: **1 and 2 immediately** (near-zero risk); 3 and 4 as
decisions; 5 only when the sender is being touched anyway; 6 probably never.

Perspective: RGB + IR MP4 for a 3 h session will be several GB. Physiological
data is not what fills the disk — but it is *pure* waste, unlike video.

### Adding what is missing

- **Session metadata.** Needed to make a recording reproducible and comparable:
  per-sensor sample rate, gain, register/config values, electrode placement,
  device serials, which EEG device, software versions, NTP status, and the
  device↔host clock fit for each Windows-tethered sensor.
  Three candidate homes — decide once:
  1. **A one-shot ROS topic recorded into the bag** (e.g. `/session/metadata`).
     Self-contained, travels with the data, survives copying. Preferred.
  2. **A sidecar JSON/YAML** next to the bag. Easy, but can be separated from the
     bag.
  3. **`metadata.yaml` `custom_data`** — cleanest conceptually *if* this rosbag2
     build supports it. Do not hand-append otherwise.
- **Event/segment markers** in the bag, so within-bag segmentation stops
  depending on the CARLA-side CSVs. `VehicleStatusPublisher` already runs per
  frame and is the cheapest seam.
- **`exg1/2_status`** in the ECG payload.
- **`fs_hz`** in the Shimmer payloads.
- **Counters** for dropped/unparseable lines and TCP state, surfaced to the
  interface.
- **Real validity on the sensor cards**, not arrival rate: ECG lead-off bits, EDA
  active-range plus current µS and a pinned/not-pinned indicator.
- **Live-buffer sizes corrected** to the actual sample rates (EDA especially).
- **EDA placement/wetting/settling fields** in session metadata: hand or foot,
  digits, solution and concentration, volume, settling duration, room temperature.

### Export design (working shape)

Per bag = per quadrant. Decided so far:

1. **A per-minute table**, one row per minute of the bag (so 20–35 rows), with
   colour coding on anything that needs a look. Sensor-agnostic row key
   (participant, session, quadrant, minute index) so every sensor contributes its
   own columns to the same table. Each row also carries the segment id(s) it
   overlaps and whether the car was parked / in a questionnaire during it —
   otherwise a parked minute looks like an artefact-ridden driving minute and
   sends you chasing a problem that isn't there.
2. **Plots** — a stack of panels on a 10 s grid (120–210 points per bag). One PNG
   per bag, roughly 1200×1000 for four stacked panels.
3. **Rendered as HTML for viewing** (agreed). Plain CSV cannot carry colour, and
   the export button already lives in a Flask app, so an HTML table costs nothing
   extra. A plain CSV alongside it for archiving is cheap and worth doing.

Per-sample and per-beat data stay in the MCAP and are regenerated on demand;
they do not belong in the export. This is only true so long as the bag carries
enough metadata to reconstruct with — hence the session-metadata item above.

---

## Pilot 1 findings (Ignacio, 2026-08-07, NVHA bag analysed in depth)

Extraction: `postprocessing/mcap_extract.py` (bag → per-topic CSV + rate/gap
summary). All counts matched `metadata.yaml` exactly. Analysis used
`device_ts_raw` as the timebase — index÷fs is wrong whenever samples are lost.

| Stream | Verdict | Key numbers |
|---|---|---|
| EDA | **Excellent** | 32 Hz, 0% loss, range 1 (100%), SCL 4.6→9.7 µS tracking arousal, 4.0 SCR/min, amplitudes to 1.5 µS |
| Tobii pupil | **Good** | 60 Hz, valid L 76.6% / R 68.1%, L/R agree, diameter=0.0 sentinel when invalid |
| ear_mar | **Flowing** | 99% face detected; but EAR median 0.57 and PERCLOS 2–15 — scale/definition needs checking vs mediapipe node |
| ECG | **Compromised** | device rate exactly 256 Hz, 0% lead-off all 5 electrodes, clean morphology — but **21.5% Bluetooth loss** in 4–9-sample bursts every ~130 ms; ~⅓ of QRS decapitated → HR trend recoverable (med ~54 bpm), HRV not |
| EMG | **Unusable this session** | configured 256 Hz (decision was 512), **28.3% loss** (16–21-sample bursts), ch2 (zygomaticus) ~flat (1% of ch1 dynamic), ch1 shows 13–15 mV sustained contact artefact from min 11.5 |
| EEG Flex | **Dried out mid-session** | Signal-level tests (blink-locked Fp average vs Tobii triggers, alpha check, amplitude): in PVHA (first quadrant, fresh saline) Fp1/Fp2 show a clean ~90–120 µV blink response (n=117) → electrodes were coupled; quality stream started ~0.7 (Overall hit 4 in min 0–4) and decayed below 1 by ~min 10. By NVHA (T+60 min): no blink coupling, no alpha, 0/4 quality, step noise → fully dry. Even at best only Pz/FC1 (~60–70 µV SD) were EEG-plausible; constant 27.5 Hz mechanical line throughout. Fix: re-wet felts at every quadrant break (~every 25–35 min), eyes-closed alpha acceptance test at session start, don't-start gate on quality |
| Self-report | **Worked** | NVHA_01–04: V=1 throughout, A=7–9 → quadrant induced as designed; D varied 7/4/8/1 with control manipulation. Only 4 reports — check against expected event count |
| Observer annot. | **Protocol issue** | 145 msgs, 3 observers; ratings near-constant (V 6–7, A 5–6) and directly contradict self-report V=1 |

**The one systemic fault: Bluetooth loss on the two high-rate Shimmer links.**
EDA (32 Hz) lost nothing; ECG (256 Hz) lost 21.5%, EMG (256 Hz) 28.3%,
in dense micro-bursts (27–70 ms) at several per second — three simultaneous
SPP links saturating one adapter. Loss is invisible to arrival-rate health
cards (rate looks plausible) and was only visible in the device counter.
Options: compact/batch the JSON lines (bytes-per-sample is the lever),
second BT adapter, or drop to the rates the radio can carry.
Also: whoever set EMG to 256 diverged from the 512 decision — resolve.


Still open until the remaining sensors are walked: the exact shared column set,
whether some sensors need a finer grid than 1 min, and how the per-sensor verdicts
combine into one per-minute verdict.

---

*Last updated: 2026-07-27. Sensors closed: Shimmer ECG, Shimmer EDA, Shimmer EMG,
Emotiv EEG, Tobii eye tracking, Camera, MediaPipe drowsiness.
Next: Voice (Rode mic).*

*Authoritative sources consulted: Shimmer EMG User Guide Rev 1.12 (EMG section,
cited by page/table throughout). Equivalent guides for ECG and GSR have **not**
been consulted — several `[UNVERIFIED]` items in those sections would likely be
settled by them, in particular whether the ECG register defaults enable lead-off
sensing.*

*Measured from real recordings: Shimmer EDA (10 files, 30 Jun 2026) and Emotiv EPOC
EEG (1 file, 57 min, 7 Jul 2026). Everything for ECG and EMG is projection —
no recordings of either exist yet.*
