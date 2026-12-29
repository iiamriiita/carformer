> **Outdated.** Use `1_practice.sh` and `2_study.sh`; see the README in the project folder.
> The paths and file names below are from the earlier setup.

Operating Guide: PRACTICE in CARLA

Manual startup guide for CARLA, optional SensoDrive wheel input, screen
recording, and the PRACTICE scenario. This workflow does not use ROS.

Recommended order:

1. CARLA Server
2. SensoDrive (only if using the wheel)
3. Start the recording launcher for the selected scenario

Do not start another instance if the corresponding process is already running. In particular, do not open two CARLA Servers or two run_segment.py instances against the same server.
1. CARLA Server

The installation on this machine is CARLA 0.9.16. In a terminal:
Bash

cd "$HOME/Documents/CARLA Versions/CARLA_0.9.16"
export CUDA_VISIBLE_DEVICES=0 SDL_HINT_CUDA_DEVICE=0
export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json
export VK_DRIVER_FILES=/usr/share/vulkan/icd.d/nvidia_icd.json
./CarlaUE4.sh \
  -carla-rpc-port=2000 \
  -RenderOffScreen \
  -quality-level=High \
  '-ini:Engine:[/Script/Engine.RendererSettings]:r.TextureStreaming=True' \
  '-ini:Engine:[/Script/Engine.RendererSettings]:r.GraphicsAdapter=0' \
  '-ini:Engine:[SystemSettings]:r.PostProcessAAQuality=4' \
  '-ini:Engine:[SystemSettings]:r.TemporalAASamples=4' \
  '-ini:Engine:[SystemSettings]:r.MaxAnisotropy=16' \
  '-ini:Engine:[SystemSettings]:r.MotionBlurQuality=0' \
  '-ini:Engine:[SystemSettings]:r.DefaultFeature.MotionBlur=0'

Leave it running. To verify that it is listening:
Bash

ss -ltnp | grep -E ':2000|:2001'

The runner switches the map if needed; PRACTICE uses Town03.
The moderate antialiasing preset (4/4) is a first test to reduce temporal
softness and GPU load without lowering the display resolution. These settings
take effect only when CARLA starts; do not restart it while a recording or
scenario is in progress.
2. SensoDrive

With the device connected, open another terminal:
Bash

cd "$HOME/Documents/SensoDrive"
./.venv/bin/sensodrive --config config.yaml run

Leave the terminal open. SensoDrive exposes a Pygame joystick directly, so no
ROS bridge is needed.

## 3. Direct wheel input (no ROS)

Use a fresh terminal without sourcing `/opt/ros/humble`:

```bash
cd "$HOME/Downloads/team-carformers-main/Scenarios"
python3 - <<'PY'
import pygame
pygame.joystick.init()
print("joysticks:", pygame.joystick.get_count())
for i in range(pygame.joystick.get_count()):
    wheel = pygame.joystick.Joystick(i)
    wheel.init()
    print(wheel.get_name(), "axes:", wheel.get_numaxes(),
          "buttons:", wheel.get_numbuttons())
PY
```

The expected device is `SensoDrive Virtual Wheel`. Its direct Pygame mapping is
steering axis 0, throttle axis 1, brake axis 2, and reverse axis 3. Released
pedals should read near zero after mapping. The runner supports keyboard input
as a fallback: W/Up accelerates, S/Down or Space brakes, A/Left and D/Right
steer, and R toggles reverse.

When this device is detected, the runner uses direct Pygame input even if ROS 2
is installed or sourced in the terminal. Confirm the startup log says
`direct Pygame joystick (SensoDrive axes): SensoDrive Virtual Wheel`; otherwise
the wheel may be connected through a different backend than the one in use.

## 4. Record a scenario and its data together (no ROS)

The launcher starts FFmpeg and the scenario runner together. Run it from the
repository root in the CARLA Python environment, without sourcing ROS:

```bash
cd "$HOME/Downloads/team-carformers-main"
python3 record_scenario.py PRACTICE
```

Use the same command with each of the four scenarios, once per group:

```bash
python3 record_scenario.py CUSTOM_BLOCKED
python3 record_scenario.py CUSTOM_DETOUR
python3 record_scenario.py CUSTOM_NEAR_MISS
```

The launcher writes to `data/recordings/P01/`, then `P02/`, and so on. It
allows one completed recording of each scenario per folder, and starts the next
folder after all four are present. A repeated scenario in an incomplete group
is rejected so recordings from different sets are not mixed.

Each successful scenario gets its own UTC-named directory containing the MP4,
runner logs, session summary, and other scenario data, for example:

```text
data/recordings/P01/PRACTICE_20261218T143642Z/
  screen.mp4
  recording.json
  runner-console.log
  scenario_data/
    runner.log
    session_summary.json
```

The display capture defaults to 3840x1080 at 30 FPS. This machine's NVIDIA
driver cannot use FFmpeg's NVENC encoder, so the launcher uses CPU-based
H.264. If recording adds too much load, reduce the encoded width:

```bash
python3 record_scenario.py PRACTICE --scale-width 1920
```

If the display resolution changes, check `xrandr --listmonitors` and pass the
new source size with `--video-size WIDTHxHEIGHT`.

Exit the scenario with `Esc` or `Q`; the launcher then finalizes the MP4 and
marks the recording complete. Pressing `Ctrl+C` leaves an incomplete attempt
under the hidden `.incomplete/` folder, which does not count toward the four.
All directory names and MP4 creation timestamps use UTC.

Inspect the recording:

```bash
VIDEO="$(find data/recordings/P01 -type f \
  -path '*/PRACTICE_*/screen.mp4' -print -quit)"
ffprobe -v error -show_entries \
  format=duration,size:stream=codec_name,width,height,avg_frame_rate \
  -of default=noprint_wrappers=1 "$VIDEO"
```

If individual frames are needed later, extract them from the MP4:

```bash
VIDEO="$(find "$PWD/data/recordings/P01" -type f \
  -path '*/PRACTICE_*/screen.mp4' -print -quit)"
FRAMES="$(dirname "$VIDEO")/frames"
mkdir -p "$FRAMES"
ffmpeg -i "$VIDEO" -fps_mode passthrough "$FRAMES/frame_%06d.png"
```

To turn that PNG sequence back into a video:

```bash
STAMP_VIDEO="$(date -u +%Y%m%dT%H%M%SZ)"
CREATED_VIDEO="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
ffmpeg -framerate 30 -i "$FRAMES/frame_%06d.png" \
  -c:v libx264 -preset ultrafast -crf 23 \
  -pix_fmt yuv420p -movflags +faststart \
  -metadata "creation_time=$CREATED_VIDEO" \
  "$(dirname "$VIDEO")/PRACTICE_${STAMP_VIDEO}_from_frames.mp4"
```

## 5. Start PRACTICE

The recording launcher above also starts PRACTICE. To run it without recording,
use the direct runner in another terminal without sourcing ROS:

```bash
cd "$HOME/Downloads/team-carformers-main/Scenarios"
python3 run_segment.py PRACTICE --loop-fps 30
```

The runner loads Town03. It reads the SensoDrive joystick directly through
Pygame; if the joystick is unavailable, use the keyboard controls above. The
30 FPS limit applies to the scenario render/control loop. Press `Esc` or `Q` to
exit.

## 6. Clean shutdown

1. Exit PRACTICE with `Esc` or `Q`.
2. Wait for the recording launcher to finalize the MP4 and print the saved
   `Pxx` folder.
3. If desired, press `Ctrl+C` in the SensoDrive terminal.
4. If desired, press `Ctrl+C` in the CARLA Server terminal.