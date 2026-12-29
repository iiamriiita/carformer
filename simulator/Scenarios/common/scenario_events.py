"""
scenario_events.py — log scripted NPC triggers and turn them into E1, E2, ...

While driving:   ScenarioEventLog.mark() appends one line per trigger to
                 <session_dir>/triggers.jsonl (wall-clock time).
After recording: build_events() converts those times to seconds into the MP4.
                 record_scenario.py saves the result as <video name>.events.json,
                 which the experiment webpage loads together with the video.

Pure stdlib; no carla, no pygame.
"""

import json
import math
import re
import time
from pathlib import Path

TRIGGERS_FILE = "triggers.jsonl"
FORMAT = "carformer-events"
VERSION = 1


class ScenarioEventLog:
    """Never raises: a logging problem must not disturb a drive."""

    def __init__(self, out_dir):
        self.path = Path(out_dir) / TRIGGERS_FILE

    def mark(self, kind, label, sim_time_s, ego=None, actor=None,
             is_event=True, note=""):
        """is_event=False: kept in the log, but not used as E1, E2, ..."""
        try:
            row = {
                "unix_time": time.time(),
                "sim_time_s": float(sim_time_s),
                "type": kind,
                "label": label,
                "is_event": bool(is_event),
            }
            if ego is not None and actor is not None:
                row.update(_relative_position(ego, actor))
            if note:
                row["note"] = note
            with self.path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(row, ensure_ascii=False) + "\n")
            print(f"[scenario_event] {label}"
                  f"{'' if is_event else ' (logged only)'}")
        except Exception as e:
            print(f"[scenario_event] WARN: could not log {label!r}: {e}")


def _relative_position(ego, actor):
    """Distance, and bearing from the car's nose (0 = straight ahead,
    +90 = right). Shows whether the participant could have seen it."""
    tf = ego.get_transform()
    loc = actor.get_location()
    dx, dy = loc.x - tf.location.x, loc.y - tf.location.y
    bearing = math.degrees(math.atan2(dy, dx)) - tf.rotation.yaw
    return {
        "distance_m": round(math.hypot(dx, dy), 1),
        "bearing_deg": round((bearing + 180.0) % 360.0 - 180.0, 1),
    }


def parse_video_start(ffmpeg_log_text):
    """Unix time of the first captured frame, from FFmpeg's x11grab input
    line ("Duration: N/A, start: 1798538656.251172, ..."); None if absent."""
    match = re.search(r"\bstart: (\d{9,}\.\d+)", ffmpeg_log_text)
    return float(match.group(1)) if match else None


def read_triggers(path):
    path = Path(path)
    if not path.is_file():
        return []
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            continue      # a line cut off by a crash
    return rows


def build_events(triggers, video_start_unix, video_file, scenario,
                 participant, timing="recorded"):
    events, logged_only = [], []
    for row in sorted(triggers, key=lambda r: r["unix_time"]):
        item = {
            "type": row["type"],
            "label": row["label"],
            "onset_sec": round(max(0.0, row["unix_time"] - video_start_unix), 2),
        }
        for key in ("distance_m", "bearing_deg", "note"):
            if key in row:
                item[key] = row[key]
        if row.get("is_event", True):
            events.append({"n": len(events) + 1, **item})
        else:
            logged_only.append(item)
    return {
        "format": FORMAT,
        "version": VERSION,
        "participant": participant,
        "scenario": scenario,
        "video_file": video_file,
        "video_start_unix": round(video_start_unix, 3),
        "timing": timing,
        "events": events,
        "logged_only": logged_only,
    }


def events_path(video_path):
    return Path(video_path).with_suffix(".events.json")


def write_events(data, video_path):
    path = events_path(video_path)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n",
                    encoding="utf-8")
    return path
