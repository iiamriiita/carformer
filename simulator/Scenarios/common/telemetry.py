"""
telemetry.py — Per-event CSV logger.

One TelemetryLogger per event. Opens a CSV at construction, appends one row
per call to log_frame(), and flushes/closes on close(). File name embeds the
event id and a UTC timestamp so concurrent or repeated sessions don't clash.

Pure stdlib (csv + datetime); no carla, no pygame.
"""

import csv
from datetime import datetime, timezone
from pathlib import Path


COLUMNS = [
    "wall_clock_utc",
    "sim_time_s",
    "real_speed_kmh",
    "displayed_speed_kmh",
    "band",
    "streak_count",
    "coin_count",
    "ego_x",
    "ego_y",
    "ego_z",
    "ego_yaw",
    "throttle",
    "brake",
    "steer",
    "event_id",
    "lap_number",
]


def _utc_now_iso():
    return datetime.now(timezone.utc).isoformat()


class TelemetryLogger:
    """Per-event CSV writer. Path lands at `<output_dir>/<event_id>.csv`.

    `output_dir` is the run's timestamped folder, so the file name is just
    the event id."""

    def __init__(self, event_id, output_dir):
        self.event_id = event_id
        out = Path(output_dir)
        out.mkdir(parents=True, exist_ok=True)
        self.path = out / f"{event_id}.csv"
        self._file = open(self.path, "w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=COLUMNS)
        self._writer.writeheader()
        self._closed = False

    def log_frame(self, **kwargs):
        """Write one row. Missing columns are written as empty strings; the
        runner is expected to supply all the columns it has and let the
        logger fill the wall-clock timestamp if it isn't passed in."""
        if self._closed:
            return
        row = {col: kwargs.get(col, "") for col in COLUMNS}
        if not row["wall_clock_utc"]:
            row["wall_clock_utc"] = _utc_now_iso()
        row["event_id"] = row["event_id"] or self.event_id
        self._writer.writerow(row)

    def close(self):
        """Flush and close. Safe to call more than once."""
        if self._closed:
            return
        self._closed = True
        try:
            self._file.flush()
            self._file.close()
        except Exception as e:
            print(f"  (telemetry close error: {e})")
