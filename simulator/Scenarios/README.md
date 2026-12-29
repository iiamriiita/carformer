# Running Practice and Custom Scenarios

This guide covers the `PRACTICE` scenario and the three `CUSTOM_*` scenarios
with the shared CARLA runner. It also explains keyboard and steering-wheel
input. The runner reads each scenario's `config.yaml`, loads the configured map,
spawns the vehicle, then runs the event listed in that config.

For the complete workstation startup sequence—including CARLA Server,
SensoDrive direct input, screen recording and clean shutdown—see
[`docs/guia_operativa_practice.md`](../docs/guia_operativa_practice.md).

## Available scenarios

| Scenario folder | CARLA map | Event ID | Description |
|---|---|---|---|
| `PRACTICE` | `Town03` | `practice_01` | Familiarization lap and parking |
| `CUSTOM_BLOCKED` | `Town03` | `scenario_1` | Follow traffic behind a delivery van |
| `CUSTOM_DETOUR` | `Town03` | `scenario_3` | Time pressure and a route detour |
| `CUSTOM_NEAR_MISS` | `Town10HD_Opt` | `scenario_2` | Pedestrian near-miss events |

`CUSTOM_NEAR_MISS` requires the `Town10HD_Opt` map to be installed in the CARLA
server. The runner switches to the map named in the scenario config, so there is
normally no need to change maps manually.

## Requirements

- CARLA 0.9.16 server running and reachable at `localhost:2000` from the client
  machine. If client and server are on different machines, provide network
  access or an SSH tunnel to that address and port.
- A Python environment with the matching CARLA Python API and `pygame`,
	`PyYAML`, and `numpy` installed.
- A display available to Pygame. The runner uses the selected display's native
	resolution by default; use `--width` and `--height` to override it.
- Optional wheel support: a joystick visible to Pygame (including SensoDrive
  Virtual Wheel). ROS is not required for this workflow.

## Start a scenario

Start the CARLA server first. From a terminal at the repository root, activate
the Python environment that contains the CARLA client API, then run:

```bash
cd Scenarios
python3 run_segment.py PRACTICE --loop-fps 30
```

The runner loop is capped at 30 FPS by default. PRACTICE has no camera-rate
override, so its camera also follows the loop rate (30 FPS). Use
`--sensor-tick 0.1` to request 10 camera frames per second if reducing render
load is more important than a smooth camera view.
Scenario output folders use UTC timestamps under `data/test_runs/<scenario>/`.
For grouped screen recordings and run data, use the repository-level
`record_scenario.py` launcher described in the operational guide. Direct runs
of `run_segment.py` continue to use the standalone scenario output folders.

Run any of the other supported scenarios by replacing the folder name:

```bash
python run_segment.py CUSTOM_BLOCKED
python run_segment.py CUSTOM_DETOUR
python run_segment.py CUSTOM_NEAR_MISS
```

To run a single event explicitly, add its event ID with `--only`:

```bash
python3 run_segment.py PRACTICE --only practice_01 --loop-fps 30
python run_segment.py CUSTOM_BLOCKED --only scenario_1
python run_segment.py CUSTOM_DETOUR --only scenario_3
python run_segment.py CUSTOM_NEAR_MISS --only scenario_2
```

For recorded counterbalanced participant runs, use:

```bash
./run_counterbalanced_recordings.sh
```

The script asks for a participant ID from `P01` through `P14`, checks that
CARLA is listening on port 2000, and records PRACTICE followed by the three
custom scenarios in the configured order. It writes the recordings to the
matching `data/recordings/Pxx/` folder.

To choose a window size, for example:

```bash
python run_segment.py CUSTOM_BLOCKED --width 1280 --height 720
```

The runner changes the CARLA map if needed, so startup may take a little while.
Do not start a second `run_segment.py` process against the same CARLA server at
the same time.

## Driving controls

All four scenarios accept keyboard input. The wheel is optional.

- `W` / `Up`: accelerate.
- `S` / `Down` or `Space`: brake.
- `A` / `Left` and `D` / `Right`: steer.
- `R`: toggle reverse.
- `Esc` or `Q`: quit the runner.

Practice and custom events show introductory instructions before enabling
driving. Follow the route/minimap and on-screen parking instructions where
shown. Custom scenarios can include traffic, pedestrians, blockades, or detours;
begin at low speed and keep clear of the wheel when force feedback is in use.

## Steering-wheel input (no ROS)

Keyboard input is always available. To use the SensoDrive wheel, start the
SensoDrive program first, then run the scenario without sourcing ROS:

```bash
cd Scenarios
python3 run_segment.py PRACTICE --loop-fps 30
```

The runner reads `SensoDrive Virtual Wheel` directly through Pygame. Its
mapping is steering axis `0`, throttle axis `1`, brake axis `2`, and reverse
axis `3`. The runner prints `direct Pygame joystick (SensoDrive axes)` when
that device is detected. If it is missing, verify that SensoDrive is running;
keyboard input remains available.

Other joystick models may use a different direct mapping. The generic Pygame
mapping and calibration settings are in `common/wheel_input.py`.

## Troubleshooting

- **Cannot connect to CARLA:** confirm the server is running, the client can
  reach `localhost:2000`, and the CARLA Python API matches the server version.
- **Map load fails:** check that the configured map is installed on the server;
  this is especially relevant to `Town10HD_Opt` for `CUSTOM_NEAR_MISS`.
- **No wheel input:** verify that SensoDrive is running and that Pygame detects
  `SensoDrive Virtual Wheel`; otherwise use keyboard input.
- **Wrong steering/pedals:** check the device's axis indexes and polarity.
  The direct SensoDrive mapping is in `common/wheel_input.py`.
- **Unexpected display size:** pass both `--width` and `--height` to the
  runner.

## Configuration files

Each scenario folder contains its own `config.yaml`, event YAML, and route
data. Edit those files to change the map, route, event selection, traffic, or
overlays. Shared runner and wheel-input code is under `common/`.
