"""
intro_sequence.py — Reusable timed intro-banner sequence.

The CANONICAL `intro_messages` implementation (Appendices 20 / 21.1 / 22 of
Scenarios/CLAUDE.md). It originally lived inline in ManualDriveHandler
(common/events/manual_drive.py); this module started as a self-contained
port for the BASELINE handlers and, as of 2026-07-28, is the single owner —
ManualDriveHandler DELEGATES here (offline-verified frame-identical against
the pre-extraction implementation, both arming modes, incl. unlock_delay_s
and the PVHA_04/05 rearm), and handlers that do NOT subclass
ManualDriveHandler (BASELINE, NVHA's ObstructedDriveHandler) construct one
directly.

YAML surface (event top-level):

    intro_messages:
      lock_driving: true|false     # false (default) = armed on first throttle
      start_delay_s: 2.0
      message_duration_s: 5.0
      unlock_delay_s: 0.0          # extra hold past the last message's onset
      voice: true|false            # true = clip-driven banners (see below)
      voice_dir: null              # optional manifest dir override, relative
                                   # to assets/audio/ (default voice/<event>)
      messages:
        - "..."

Semantics (as-built, owner-tuned):
  - lock_driving true: armed on the event's FIRST frame (via update());
    lock_engaged() is True (the caller overwrites the shared control with a
    brake hold — the §17.4 pattern, no hand_brake) until the ONSET of the
    LAST message plus unlock_delay_s
    (t0 + start_delay_s + (N-1) * message_duration_s + unlock_delay_s;
    with voice, the (N-1)*duration term becomes the sum of the first N-1
    per-banner durations).
    The last message still renders its full dwell while the participant is
    already free to drive.
  - lock_driving false: armed on the first throttle press
    (> THROTTLE_ARM_THRESHOLD, read after the caller's input merge so wheel
    pedals count too).
  - Once armed the schedule runs on sim time — stopping does not pause it.
    NOT the PauseController: sim time ticks, telemetry logs, the world
    runs, and no quadrant-timer pause hook is called (NVHA's countdown
    keeps burning through an intro lock — deliberate asymmetry vs its
    questionnaire pauses).
  - Each message change blanks the banner for INTRO_TRANSITION_GAP_S, then
    the next message appears steady (single blink; the first message has
    no gap). Log lines carry the real event_id prefix.

Voiced banners (`voice: true`, PVHA voice-over integration 2026-08-05;
behavioural spec = the owner-approved ../intro_preview.py clip mode):
  - The event's clips + schedule come from
    assets/audio/voice/<event_id>/manifest.json (`banners` rows).
  - Per-banner dwell = that banner's clip length: the runtime
    Sound.get_length() when it agrees with the manifest's duration_s
    (±DURATION_MISMATCH_WARN_S), otherwise the manifest value with a
    warning. The manifest deliberately wins on real disagreement — a
    banner that switches text MID-clip (pvha_01 banner 2/3 share L02.wav)
    stores only its own share of the clip as duration_s.
  - Each banner's clip fires ONCE at that banner's ONSET (before the
    blink gap) through AudioManager's VOICE role, so the existing
    ambience ducking applies — ambience beds keep playing under the
    voice, never stopped or paused. A null clip shows the banner for its
    duration with no new playback (the previous clip keeps running).
  - Missing manifest / missing clip files degrade per the audio
    contract: one warning, silent banners, fixed-duration fallback where
    the manifest itself is gone. Never a crash.
  - Without `voice` the schedule math is the exact fixed
    message_duration_s arithmetic used since §20 — non-voiced events
    (NVHA/NVLA/BASELINE) are byte-identical to before.
"""

from common import audio
from common.overlays import text_banner

# Intro-message transition gap: at each message CHANGE the previous banner
# disappears and the slot stays BLANK for INTRO_TRANSITION_GAP_S, then the
# next message appears and holds steady — one single blink per transition
# (owner design, 2026-07-22; replaces the earlier 4 Hz double-flash). The
# FIRST message of the sequence appears without a gap (nothing precedes
# it). The gap lives inside the message's 5 s slot, so the schedule is
# unchanged. (Moved here from common/events/manual_drive.py, which
# re-exports it for its subclasses.)
INTRO_TRANSITION_GAP_S = 0.5

INTRO_Y_FRACTION = 0.18

# Throttle level that arms a throttle-armed (lock_driving: false) sequence.
THROTTLE_ARM_THRESHOLD = 0.05

# Voiced banners: tolerated gap between a clip's runtime length and the
# manifest's duration_s before the schedule warns and the manifest wins.
DURATION_MISMATCH_WARN_S = 0.15


class IntroSequence:
    """Timed banner sequence driven by an event YAML `intro_messages:`
    block. Without the block every method is a cheap no-op."""

    def __init__(self, event_yaml, event_id):
        self.event_id = event_id
        intro = (event_yaml or {}).get("intro_messages") or {}
        self._msgs = [str(m) for m in (intro.get("messages") or [])]
        self._start_delay_s = float(intro.get("start_delay_s", 2.0))
        self._msg_duration_s = float(intro.get("message_duration_s", 5.0))
        self._lock = bool(intro.get("lock_driving", False))
        # Extra hold AFTER the last message appears before the lock
        # releases (e.g. PVHA_04/05 launch 3 s into their practice line).
        # Default 0.0 = unlock exactly at the last message's onset.
        self._unlock_delay_s = float(intro.get("unlock_delay_s", 0.0))
        self._t0 = None            # arm stamp
        self._last_idx = None      # one-shot log gate
        self._unlock_logged = False
        # Voiced banners (clip-driven durations). _durations stays None
        # for non-voiced sequences, and EVERY schedule method keeps the
        # original fixed-duration arithmetic on that path — byte-identical
        # behaviour for events without `voice`.
        self._voice_dir = intro.get("voice_dir")
        self._voice = bool(intro.get("voice")) or bool(self._voice_dir)
        self._voice_manifest = None   # parsed manifest dict (voice mode)
        self._durations = None        # per-banner dwell list (voice mode)
        self._clips = None            # per-banner assets-relative paths
        self._clips_fired = set()     # one-shot gates, keyed by index
        if self._voice and self._msgs:
            self._load_voice_schedule()

    def _load_voice_schedule(self):
        """Resolve per-banner durations + clip paths from the event's
        voice manifest. On any failure the sequence falls back to the
        fixed message_duration_s schedule (with a warning) — silent
        degradation, never a crash."""
        man = audio.voice_manifest(self.event_id, self._voice_dir,
                                   warn_missing=True)
        rows = (man or {}).get("banners") or []
        if not rows:
            print(f"[audio] {self.event_id}: intro voice requested but no "
                  f"usable manifest banners; using fixed "
                  f"{self._msg_duration_s:.0f}s messages, silent")
            self._voice = False
            return
        if len(rows) != len(self._msgs):
            print(f"[audio] {self.event_id}: voice manifest has "
                  f"{len(rows)} banners but the YAML has "
                  f"{len(self._msgs)} messages — extra messages fall "
                  f"back to message_duration_s, silent")
        durations, clips = [], []
        for i in range(len(self._msgs)):
            row = rows[i] if i < len(rows) else {}
            clip = audio.voice_clip(self.event_id, row.get("clip"),
                                    self._voice_dir)
            man_dur = row.get("duration_s")
            if man_dur is not None:
                # Hand-authored manifests: a decimal comma or a stray unit
                # ("8,59" / "8.59s") must degrade to the clip's own length
                # (or the fixed fallback), not raise out of a handler's
                # __init__ and abort the segment.
                try:
                    man_dur = float(man_dur)
                except (TypeError, ValueError):
                    print(f"[audio] {self.event_id}: banner {i + 1} "
                          f"duration_s={man_dur!r} is not a number; "
                          f"using the clip length instead")
                    man_dur = None
            run_dur = audio.duration(clip) if clip else None
            if man_dur is None and run_dur is None:
                dur = self._msg_duration_s
            elif man_dur is None:
                dur = run_dur
            elif run_dur is None:
                dur = man_dur
            elif abs(run_dur - man_dur) > DURATION_MISMATCH_WARN_S:
                # Deliberate for mid-clip banner switches: a clip shared
                # with a following null-clip banner is longer than the
                # first banner's own share (duration_s).
                print(f"[audio] {self.event_id}: banner {i + 1} clip "
                      f"{row.get('clip')} is {run_dur:.2f}s but the "
                      f"manifest says {man_dur:.2f}s; using the manifest")
                dur = man_dur
            else:
                dur = run_dur
            durations.append(float(dur))
            clips.append(clip)
        self._voice_manifest = man
        self._durations = durations
        self._clips = clips
        print(f"[audio] {self.event_id}: voiced intro — "
              f"{sum(1 for c in clips if c)} clips over "
              f"{len(durations)} banners, schedule "
              f"{self._start_delay_s + sum(durations):.1f}s")

    @property
    def configured(self):
        return bool(self._msgs)

    @property
    def lock_driving(self):
        return self._lock

    @property
    def armed(self):
        return self._t0 is not None

    @property
    def voice_manifest(self):
        """The parsed voice manifest when voiced banners are active, else
        None. PVHA_04/05 read their `practice` section from here."""
        return self._voice_manifest

    def voice_clip_path(self, filename):
        """Assets-relative path for a clip named in this event's voice
        manifest (respects a voice_dir override). None passthrough."""
        return audio.voice_clip(self.event_id, filename, self._voice_dir)

    def update(self, sim_time_s, throttle=0.0):
        """Per-frame arming, both modes: lock_driving arms on the FIRST
        call (the event's first frame; throttle ignored), otherwise on the
        first throttle press. Call AFTER the frame's input merge so one
        check covers wheel and keyboard alike. Idempotent once armed; a
        complete no-op without a configured message list."""
        if not self._msgs or self._t0 is not None:
            return
        if self._lock or throttle > THROTTLE_ARM_THRESHOLD:
            self.arm(sim_time_s)

    def arm(self, sim_time_s):
        """Idempotent. update() calls this; callers that do their own
        arming (the BASELINE handlers) may call it directly."""
        if not self._msgs or self._t0 is not None:
            return
        self._t0 = sim_time_s
        if self._lock:
            print(f"[runner] {self.event_id}: driving locked for "
                  f"instructions")
        else:
            print(f"[runner] {self.event_id}: intro sequence armed "
                  f"(first throttle at sim_t={sim_time_s:.1f}s)")

    def rearm(self, messages, message_duration_s, sim_time_s,
              start_delay_s=0.0, durations=None, clips=None):
        """Replace the message set and restart the schedule NOW, without a
        drive-lock (PVHA_04/05 practice end-messages reuse the pipeline —
        same renderer, same transition gap; §22.2). Resets the one-shot
        message-log gate so the new sequence logs its own lines.

        `durations` (per-message dwell list) and `clips` (per-message
        assets-relative paths, None entries = silent) opt the re-armed
        sequence into the voiced-banner path — PVHA_04/05 pass their
        end_1/end_2 clips with dwell = max(end_message_duration_s, clip
        length). Omitted = the historical fixed-duration behaviour."""
        self._msgs = [str(m) for m in messages]
        self._msg_duration_s = float(message_duration_s)
        self._start_delay_s = float(start_delay_s)
        self._lock = False          # never re-lock the car
        self._t0 = sim_time_s
        self._last_idx = None
        self._durations = ([float(d) for d in durations]
                           if durations else None)
        self._clips = list(clips) if clips else None
        self._clips_fired = set()

    def _last_onset_offset(self):
        """Offset (from t0) of the LAST message's onset — the lock-release
        anchor. Voice mode: cumulative per-banner durations."""
        if self._durations is None:
            return (self._start_delay_s
                    + (len(self._msgs) - 1) * self._msg_duration_s)
        return self._start_delay_s + sum(self._durations[:-1])

    def lock_engaged(self, sim_time_s):
        """True while the lock_driving window holds the car: from the first
        frame until the ONSET of the last message (+ unlock_delay_s). Logs
        the unlock once, on the first disengaged call."""
        if not (self._lock and self._msgs):
            return False
        if self._t0 is None:
            return True      # pre-arm frame (defensive)
        unlock_at = (self._t0 + self._last_onset_offset()
                     + self._unlock_delay_s)
        if sim_time_s < unlock_at:
            return True
        if not self._unlock_logged:
            self._unlock_logged = True
            print(f"[runner] {self.event_id}: driving unlocked at final "
                  f"intro message (locked {sim_time_s - self._t0:.1f}s)")
        return False

    def all_shown(self, sim_time_s):
        """True once the LAST message's full dwell has elapsed. Used by the
        BASELINE autopilot handlers to start the engage countdown only
        after the instructions are gone."""
        if not self._msgs:
            return True
        if self._t0 is None:
            return False
        if self._durations is None:
            end_at = (self._t0 + self._start_delay_s
                      + len(self._msgs) * self._msg_duration_s)
        else:
            end_at = (self._t0 + self._start_delay_s
                      + sum(self._durations))
        return sim_time_s >= end_at

    def active_index(self, sim_time_s):
        """Index of the currently active message, or None (not yet armed /
        still in the start delay / sequence finished)."""
        if not self._msgs or self._t0 is None:
            return None
        elapsed = sim_time_s - self._t0 - self._start_delay_s
        if elapsed < 0.0:
            return None
        if self._durations is None:
            idx = int(elapsed // self._msg_duration_s)
            if idx >= len(self._msgs):
                return None
            return idx
        t = 0.0
        for i, dur in enumerate(self._durations):
            t += dur
            if elapsed < t:
                return i
        return None

    def _onset_offset(self, idx):
        """Offset (from t0) of message idx's onset."""
        if self._durations is None:
            return self._start_delay_s + idx * self._msg_duration_s
        return self._start_delay_s + sum(self._durations[:idx])

    def draw(self, display, sim_time_s):
        idx = self.active_index(sim_time_s)
        if idx is None:
            return
        if idx != self._last_idx:
            self._last_idx = idx
            print(f"[runner] {self.event_id}: intro message "
                  f"{idx + 1}/{len(self._msgs)}")
        # Voiced banners: the banner's clip fires ONCE at its onset —
        # BEFORE the blink gap (the voice starts while the slot is still
        # blank, exactly like the approved preview). A None clip keeps
        # whatever is already playing (mid-clip banner switch).
        if self._clips is not None and idx not in self._clips_fired:
            self._clips_fired.add(idx)
            if self._clips[idx]:
                audio.voice(self._clips[idx])
        # Transition gap: blank the slot for the first part of every
        # message EXCEPT the first (log above stays one-shot).
        t_into = sim_time_s - self._t0 - self._onset_offset(idx)
        if idx > 0 and t_into < INTRO_TRANSITION_GAP_S:
            return
        text_banner.draw(display, self._msgs[idx],
                         y_fraction=INTRO_Y_FRACTION)
