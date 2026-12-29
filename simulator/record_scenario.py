#!/usr/bin/env python3
"""Record one scenario: screen video, log and driving data in ONE folder.

data/recordings/Pxx/<SCENARIO>_<UTC time>/
    Pxx_<SCENARIO>_<UTC time>.mp4   screen recording
    <event id>.csv                  speed, position, steering, pedals
    session_summary.json            end state of the drive
    runner.log                      full console output
    recording.json                  what was recorded and when
    Pxx_..._<UTC time>.events.json  E1, E2, ... in seconds into the video
    triggers.jsonl, ffmpeg.log      raw trigger times and FFmpeg output
"""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

from Scenarios.common.recording_groups import (
    SCENARIOS,
    choose_recording_group,
    completed_scenarios,
)
from Scenarios.common.scenario_events import (
    TRIGGERS_FILE,
    build_events,
    parse_video_start,
    read_triggers,
    write_events,
)


ROOT = Path(__file__).resolve().parent
RUNNER = ROOT / "Scenarios" / "run_segment.py"


def parse_args():
    parser = argparse.ArgumentParser(
        description="Capture the screen and scenario data into P01, P02, etc."
    )
    parser.add_argument("scenario", choices=SCENARIOS)
    parser.add_argument("--video-size", default="3840x1080",
                        help="X11 capture size (default: 3840x1080).")
    parser.add_argument("--capture-fps", type=int, default=30,
                        help="Screen capture rate (default: 30).")
    parser.add_argument("--scale-width", type=int, default=None,
                        help="Optional encoded video width, e.g. 1920.")
    parser.add_argument("--participant-group", metavar="Pxx",
                        help="Write to a specific participant recording folder.")
    parser.add_argument("--plan", action="store_true",
                        help="Show the next output location without recording.")
    args, runner_args = parser.parse_known_args()
    if args.capture_fps < 1:
        parser.error("--capture-fps must be at least 1")
    if args.scale_width is not None and args.scale_width < 1:
        parser.error("--scale-width must be at least 1")
    if (args.participant_group is not None and
            not re.fullmatch(r"P[0-9]{2,}", args.participant_group)):
        parser.error("--participant-group must have the form Pxx")
    if not re.fullmatch(r"[1-9][0-9]*x[1-9][0-9]*", args.video_size):
        parser.error("--video-size must have the form WIDTHxHEIGHT")
    if any(arg == "--session-dir" or arg.startswith("--session-dir=")
           for arg in runner_args):
        parser.error("The recorder sets --session-dir automatically")
    return args, runner_args


def stop_process(process, timeout=30):
    if process is None or process.poll() is not None:
        return process.returncode if process is not None else None
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        return process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            return process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            return process.wait()


def save_events(staging_dir, video_path, scenario, participant):
    """Write <video>.events.json for the webpage. Never raises: the recording
    is kept either way, and events can still be marked by hand."""
    try:
        triggers = read_triggers(staging_dir / TRIGGERS_FILE)
        if not triggers:
            return
        start = parse_video_start((staging_dir / "ffmpeg.log").read_text(
            encoding="utf-8", errors="replace"))
        if start is None:
            print("WARNING: FFmpeg did not report when the video started, so "
                  "no events file was made. Mark the events by hand.")
            return
        data = build_events(triggers, start, video_path.name, scenario,
                            participant)
        path = write_events(data, video_path)
        listing = ", ".join(f"E{e['n']} {e['onset_sec']:.2f}s"
                            for e in data["events"])
        print(f"Events file: {path.name} ({listing or 'no events'})")
    except Exception as e:
        print(f"WARNING: could not make the events file: {e}")


def confirm_early_end():
    """The drive stopped before parking: only the operator can accept that."""
    print("\nWARNING: this drive ended before the car was parked.")
    if not sys.stdin.isatty():
        return False
    try:
        answer = input("Keep it as this participant's recording? [y/N] ")
    except (EOFError, KeyboardInterrupt):
        return False
    return answer.strip().lower() in ("y", "yes")


def main():
    args, runner_args = parse_args()
    recordings_root = ROOT / "data" / "recordings"
    if args.participant_group is not None:
        # An explicit participant never depends on earlier folders being full,
        # so a drop-out does not block the people after them.
        group_dir = recordings_root / args.participant_group
        if (group_dir.is_dir()
                and args.scenario in completed_scenarios(group_dir)):
            raise SystemExit(f"{args.participant_group} already has a "
                             f"{args.scenario} recording.")
    else:
        group_dir = choose_recording_group(recordings_root, args.scenario)
    started = datetime.now(timezone.utc)
    stamp = started.strftime("%Y%m%dT%H%M%SZ")
    recording_name = f"{args.scenario}_{stamp}"
    final_dir = group_dir / recording_name

    if args.plan:
        print(f"Group: {group_dir}")
        print(f"Recording: {final_dir}")
        return 0

    display = os.environ.get("DISPLAY")
    if not display:
        raise SystemExit("DISPLAY is unset; run this from the graphical session.")
    if final_dir.exists():
        raise SystemExit(f"Recording path already exists: {final_dir}")

    staging_dir = group_dir / ".incomplete" / recording_name
    video_path = staging_dir / f"{group_dir.name}_{recording_name}.mp4"
    console_log_path = staging_dir / "runner.log"
    ffmpeg_log_path = staging_dir / "ffmpeg.log"
    staging_dir.mkdir(parents=True)
    print(f"Recording {args.scenario} into {group_dir.name}; "
          f"completed scenarios: "
          f"{', '.join(sorted(completed_scenarios(group_dir))) or 'none'}")
    print("The MP4 is finalized when the drive ends. "
          "Esc/Q ends a drive early.")

    created = started.isoformat(timespec="seconds").replace("+00:00", "Z")
    ffmpeg_command = [
        "ffmpeg", "-hide_banner", "-nostats",
        "-f", "x11grab", "-framerate", str(args.capture_fps),
        "-video_size", args.video_size, "-i", display,
    ]
    if args.scale_width is not None:
        ffmpeg_command.extend(["-vf", f"scale={args.scale_width}:-2"])
    ffmpeg_command.extend([
        "-c:v", "libx264", "-preset", "ultrafast", "-crf", "23",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        "-metadata", f"creation_time={created}", str(video_path),
    ])
    runner_command = [
        # -u: the runner ends in os._exit(), which drops buffered output.
        sys.executable, "-u", str(RUNNER), args.scenario,
        "--session-dir", str(staging_dir), "--no-log-file",
        *runner_args,
    ]
    if not any(arg == "--loop-fps" or arg.startswith("--loop-fps=")
               for arg in runner_args):
        runner_command.extend(["--loop-fps", "30"])

    ffmpeg_process = None
    runner_process = None
    runner_returncode = None
    interrupted = False
    ffmpeg_returncode = None
    try:
        # FFmpeg's log holds the exact time of the first video frame.
        with ffmpeg_log_path.open("wb") as ffmpeg_log:
            ffmpeg_process = subprocess.Popen(
                ffmpeg_command, start_new_session=True,
                stdin=subprocess.DEVNULL,  # or it swallows the operator's keys
                stdout=ffmpeg_log, stderr=subprocess.STDOUT,
            )
        time.sleep(1)
        if ffmpeg_process.poll() is not None:
            print(ffmpeg_log_path.read_text(errors="replace")[-2000:])
            raise RuntimeError(
                f"FFmpeg exited before the scenario started "
                f"(code {ffmpeg_process.returncode})."
            )

        with console_log_path.open("w", encoding="utf-8", buffering=1) as log:
            runner_process = subprocess.Popen(
                runner_command,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
                start_new_session=True,
            )
            try:
                for line in runner_process.stdout:
                    print(line, end="")
                    log.write(line)
            except KeyboardInterrupt:
                interrupted = True
                print("\nStopping scenario; finalizing the screen recording.")
            finally:
                if runner_process.poll() is None:
                    stop_process(runner_process)
                runner_process.stdout.close()
            runner_returncode = runner_process.wait()
    except KeyboardInterrupt:
        interrupted = True
        print("\nStopping recording.")
    finally:
        if runner_process is not None and runner_process.poll() is None:
            stop_process(runner_process)
        if ffmpeg_process is not None:
            ffmpeg_returncode = stop_process(ffmpeg_process)

    video_ok = video_path.is_file() and video_path.stat().st_size > 0
    ffmpeg_ok = ffmpeg_returncode in (0, 255)
    log_text = (console_log_path.read_text(encoding="utf-8", errors="replace")
                if console_log_path.is_file() else "")
    # run_segment.py exits 0 even after a crash or an early Esc, so the log
    # decides: a finished drive has parked, or was ended with the finish button
    # after its time ran out, and has no unhandled exception.
    crashed = "UNHANDLED EXCEPTION" in log_text
    time_up = "event_finished_time_up" in log_text
    reached_end = "event_would_end_here" in log_text and not time_up
    files_ok = (not interrupted and runner_returncode == 0 and video_ok
                and ffmpeg_ok and not crashed)
    keep = files_ok and (reached_end or time_up or confirm_early_end())
    if keep:
        save_events(staging_dir, video_path, args.scenario, group_dir.name)
        manifest = {
            "scenario": args.scenario,
            "status": "complete",
            "started_at_utc": created,
            "completed_at_utc": datetime.now(timezone.utc).isoformat(
                timespec="seconds"
            ).replace("+00:00", "Z"),
            "capture_fps": args.capture_fps,
            "video_size": args.video_size,
            "encoded_width": args.scale_width,
            "screen_video": video_path.name,
            "reached_parking": reached_end,
            "ended_by": ("time_up_button" if time_up else
                         "parked" if reached_end else "operator_confirmed"),
        }
        with (staging_dir / "recording.json").open(
                "w", encoding="utf-8") as manifest_file:
            json.dump(manifest, manifest_file, indent=2)
            manifest_file.write("\n")
        final_dir.parent.mkdir(parents=True, exist_ok=True)
        staging_dir.rename(final_dir)
        completed = completed_scenarios(group_dir)
        print(f"Saved recording and scenario data: {final_dir}")
        print(f"{group_dir.name}: {len(completed)}/{len(SCENARIOS)} scenarios "
              f"complete")
        return 0

    if crashed:
        print("The scenario crashed; see runner.log.")
    print(f"Recording was not marked complete. Partial files remain in "
          f"{staging_dir}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
