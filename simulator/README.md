# CarFormer driving study

Records one PRACTICE drive and three custom CARLA 0.9.16 scenarios per participant.
The recordings are then opened by hand in the experiment page:
https://iiamriiita.github.io/carformer/

| Scenario | Map | Name on the experiment page |
|---|---|---|
| `PRACTICE` | Town03 | (not used there) |
| `CUSTOM_BLOCKED` | Town03 | Blocked |
| `CUSTOM_NEAR_MISS` | Town10HD_Opt | Near miss |
| `CUSTOM_DETOUR` | Town03 | Time pressure + detour |

## Install on a new computer

Needs Ubuntu 24.04, an NVIDIA graphics card with its driver, about 60 GB of free disk
space and a Logitech G29 wheel (the keyboard also works).

```bash
git clone https://github.com/iiamriiita/carformer.git
cd carformer/simulator
./setup.sh
```

`setup.sh` installs the Python packages and downloads CARLA 0.9.16 (8.3 GB) from its
official server. CARLA is not in this repository because GitHub allows at most 100 MB
per file. Both maps used here are part of that download.

## Record a participant

On the simulator's own desktop:

```bash
./1_practice.sh P01   # restarts CARLA, checks the computer, records PRACTICE
./2_study.sh P01      # records the three custom scenarios in this person's order
```

`./run_counterbalanced_recordings.sh P01` runs both. If something stops, run the same
script again: finished drives are offered as "keep and skip" or "record again".

- PRACTICE ends when the driver parks, hears the chime and drives off again.
- Custom scenarios run at night in fog, with the headlights on (`weather_start`,
  `weather_end` and `headlights_on` in each `events/scenario_*.yaml`).
- When the time is almost up, the map shows the way to the parking spot (blue line,
  green **P**, distance left). It is planned again if the driver takes another road.
- `CUSTOM_DETOUR` shows the way to one fixed `destination` (`events/scenario_3.yaml`) during the
  whole drive. The car parks there, also when it arrives before the time is up.
  At a roadblock the blue line disappears until the driver has found another way by themselves
  (or for at most `search_max_s`); then it comes back. `triggers.jsonl` logs that moment.
- Custom scenarios end when the car is parked at the arrow and the researcher presses **K**.
- If the time runs out and the car is not parked, a green **FINISH SCENARIO** button
  appears. Press **K** or click it: the round is saved as complete, with its MP4, and
  `recording.json` says `"ended_by": "time_up_button"`.
- A drive that ends before parking (Esc, Q, crash) is only saved as complete if you say so.

## Counterbalancing

P01-P30, repeating every 6 people, so each order is used 5 times:

| Participants | Order |
|---|---|
| P01 07 13 19 25 | Blocked, Near miss, Detour |
| P02 08 14 20 26 | Blocked, Detour, Near miss |
| P03 09 15 21 27 | Near miss, Blocked, Detour |
| P04 10 16 22 28 | Near miss, Detour, Blocked |
| P05 11 17 23 29 | Detour, Blocked, Near miss |
| P06 12 18 24 30 | Detour, Near miss, Blocked |

## Data

Everything is under `data/`:

```
data/recordings/P01/CUSTOM_BLOCKED_<UTC time>/
    P01_CUSTOM_BLOCKED_<UTC time>.mp4   screen recording (no sound)
    scenario_1.csv                      speed, position, steering, pedals
    session_summary.json                end state of the drive
    runner.log                          console output
    recording.json                      what was recorded and when
    P01_CUSTOM_BLOCKED_<UTC time>.events.json   E1, E2, ... for the webpage
    triggers.jsonl, ffmpeg.log          raw trigger times, FFmpeg output
data/recordings/P01/.incomplete/        failed, stopped or replaced drives
data/test_runs/                         drives started without recording
data/logs/                              CARLA server logs
```

**Events.** The simulator logs every scripted trigger, and the recorder converts it to
seconds into the video. On the webpage, choose the MP4 and its `.events.json` together.

| Scenario | Event starts when |
|---|---|
| `CUSTOM_BLOCKED` | the van stops suddenly, 4 times, with the car about 1.4-2 s behind it (a stop at the same moment as the parking cue is logged only) |
| `CUSTOM_NEAR_MISS` | a pedestrian starts crossing, about 2 s before the car gets there |
| `CUSTOM_DETOUR` | the message about a roadblock appears, about 55 m before it (truck and bus stand there from the start) |

`distance_m` and `bearing_deg` (0 = straight ahead) show whether it could be seen.

Videos exist only on this computer; the webpage does not upload them. Back up `data/`.

## Layout

```
1_practice.sh, 2_study.sh           what you run for each participant
study_common.sh                     shared by both: CARLA start/stop, order, checks
record_scenario.py                  one drive, with screen capture
Scenarios/run_segment.py            runs one drive without recording
Scenarios/<SCENARIO>/               config.yaml, route.json, events/*.yaml
Scenarios/common/                   shared code
Scenarios/common/events/nvla/       base class of the custom scenarios (do not remove)
```

There is no ROS or local web interface. The Logitech G29 is read directly by Pygame.
`docs/session_store.md`, `docs/sensor_data_reference.md` and `docs/review_workflow.md`
describe the earlier ROS-based setup and do not apply here.
