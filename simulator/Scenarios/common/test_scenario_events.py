from scenario_events import (
    ScenarioEventLog, build_events, events_path, parse_video_start,
    read_triggers, write_events,
)


def test_video_start_from_ffmpeg_log():
    text = ("Input #0, x11grab, from ':1':\n"
            "  Duration: N/A, start: 1798538656.251172, bitrate: 73728 kb/s\n")
    assert parse_video_start(text) == 1798538656.251172
    assert parse_video_start("Duration: N/A, start: 0.000000") is None


def test_events_are_numbered_and_logged_only_is_separate():
    rows = [
        {"unix_time": 130.0, "type": "van_stop", "label": "Stop 2"},
        {"unix_time": 110.5, "type": "van_stop", "label": "Stop 1", "distance_m": 9.0},
        {"unix_time": 150.0, "type": "van_stop", "label": "Stop 3", "is_event": False},
    ]
    data = build_events(rows, 100.0, "a.mp4", "CUSTOM_BLOCKED", "P01")
    assert [(e["n"], e["label"], e["onset_sec"]) for e in data["events"]] == [
        (1, "Stop 1", 10.5), (2, "Stop 2", 30.0)]
    assert data["events"][0]["distance_m"] == 9.0
    assert [e["label"] for e in data["logged_only"]] == ["Stop 3"]


def test_log_round_trip_and_cut_off_line(tmp_path):
    log = ScenarioEventLog(tmp_path)
    log.mark("roadblock", "Roadblock 1", 12.0)
    with log.path.open("a") as f:
        f.write('{"unix_time": 1')
    rows = read_triggers(log.path)
    assert len(rows) == 1 and rows[0]["label"] == "Roadblock 1"
    video = tmp_path / "P01_X.mp4"
    out = write_events(build_events(rows, rows[0]["unix_time"], video.name, "X", "P01"), video)
    assert out == events_path(video) and out.name == "P01_X.events.json"


def test_mark_never_raises(tmp_path):
    ScenarioEventLog(tmp_path / "missing").mark("x", "x", 0.0)
