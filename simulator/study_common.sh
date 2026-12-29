# Shared by 1_practice.sh and 2_study.sh. Not run directly.

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CARLA_ROOT="${CARLA_ROOT:-$HOME/CARLA_0.9.16}"
CARLA_PORT=2000
CARLA_START_TIMEOUT_S=120
MAX_PARTICIPANT=30
# CARLA's route planner: without it CUSTOM_DETOUR never recalculates the route.
export PYTHONPATH="$CARLA_ROOT/PythonAPI/carla${PYTHONPATH:+:$PYTHONPATH}"
export PYGAME_HIDE_SUPPORT_PROMPT=1 PYTHONWARNINGS=ignore

say()  { printf '\n=== %s\n' "$*"; }
die()  { printf '\nERROR: %s\n' "$*" >&2; exit 1; }

# Keep a double-clicked terminal window open so the last message can be read.
hold_window() { [[ -t 0 ]] && read -r -p "Press Enter to close. " _; }

ask_participant() {
    PARTICIPANT="${1:-}"
    [[ -n "$PARTICIPANT" ]] || read -r -p "Participant ID (P01 to P$MAX_PARTICIPANT): " PARTICIPANT
    PARTICIPANT="${PARTICIPANT^^}"
    [[ "$PARTICIPANT" =~ ^P([0-9]{2})$ ]] || die "Enter an ID from P01 to P$MAX_PARTICIPANT."
    NUMBER=$((10#${BASH_REMATCH[1]}))
    (( NUMBER >= 1 && NUMBER <= MAX_PARTICIPANT )) || die "Enter an ID from P01 to P$MAX_PARTICIPANT."
    GROUP_DIR="$ROOT/data/recordings/$PARTICIPANT"
}

# Counterbalancing: all 6 orders of the 3 scenarios, repeating every 6 people
# (P01-P30 = each order 5 times). Same order as the experiment webpage.
set_order() {
    case $(( ($1 - 1) % 6 )) in
        0) ORDER=(CUSTOM_BLOCKED   CUSTOM_NEAR_MISS CUSTOM_DETOUR) ;;
        1) ORDER=(CUSTOM_BLOCKED   CUSTOM_DETOUR    CUSTOM_NEAR_MISS) ;;
        2) ORDER=(CUSTOM_NEAR_MISS CUSTOM_BLOCKED   CUSTOM_DETOUR) ;;
        3) ORDER=(CUSTOM_NEAR_MISS CUSTOM_DETOUR    CUSTOM_BLOCKED) ;;
        4) ORDER=(CUSTOM_DETOUR    CUSTOM_BLOCKED   CUSTOM_NEAR_MISS) ;;
        5) ORDER=(CUSTOM_DETOUR    CUSTOM_NEAR_MISS CUSTOM_BLOCKED) ;;
    esac
}

take_lock() {
    mkdir -p "$ROOT/data"
    exec 9>"$ROOT/data/.study.lock"
    flock -n 9 || die "A study script is already running in another window."
    local busy
    busy="$(pgrep -af '^[^ ]*python[^ ]* .*(record_scenario|run_segment)\.py' || true)"
    [[ -z "$busy" ]] || die "A drive is still running; finish it first:
$busy"
}

preflight() {
    say "Checking this computer"
    [[ -n "${DISPLAY:-}" ]] || die "No display. Run this on the simulator's own desktop, not over SSH."
    command -v ffmpeg >/dev/null || die "ffmpeg is not installed."
    [[ -x "$CARLA_ROOT/CarlaUE4.sh" ]] || die "CARLA not found in $CARLA_ROOT."
    python3 -c 'import carla, pygame, yaml, numpy
from agents.navigation.global_route_planner import GlobalRoutePlanner' \
        || die "A Python package is missing (see the line above)."
    local free_gb
    free_gb=$(df --output=avail -BG "$ROOT" | tail -1 | tr -dc 0-9)
    (( free_gb >= 10 )) || die "Only ${free_gb} GB of disk space left; 10 GB needed."
    local wheel
    wheel="$(SDL_VIDEODRIVER=dummy python3 -c 'import pygame
pygame.init()
print(", ".join(pygame.joystick.Joystick(i).get_name() for i in range(pygame.joystick.get_count())))')"
    if [[ -n "$wheel" ]]; then
        echo "Wheel: $wheel"
    else
        echo "WARNING: no steering wheel found. Only the keyboard would work."
        read -r -p "Continue without the wheel? [y/N] " a
        [[ "${a,,}" == y* ]] || die "Plug in the wheel, switch it on and start again."
    fi
    echo "Free disk space: ${free_gb} GB"
}

carla_pids() { pgrep -u "$(id -u)" -x 'CarlaUE4-Linux-' || true; }
port_open()  { ss -ltnH "sport = :$CARLA_PORT" | grep -q .; }

stop_carla() {
    local pids i
    pids="$(carla_pids)"
    if [[ -n "$pids" ]]; then
        say "Closing the old CARLA server"
        kill $pids 2>/dev/null
        for i in {1..15}; do [[ -z "$(carla_pids)" ]] && break; sleep 1; done
        pids="$(carla_pids)"
        [[ -z "$pids" ]] || { kill -9 $pids 2>/dev/null; sleep 2; }
        [[ -z "$(carla_pids)" ]] || die "Could not close the old CARLA server."
    fi
    for i in {1..20}; do port_open || return 0; sleep 1; done
    die "Port $CARLA_PORT is still in use by another program."
}

# carla_ready <map>: true once the server answers and has <map> loaded.
carla_ready() {
    timeout 240 python3 - "$CARLA_PORT" "$1" <<'PY'
import sys, time
import carla
port, want = int(sys.argv[1]), sys.argv[2]
try:
    client = carla.Client("127.0.0.1", port)
    client.set_timeout(10.0)
    world = client.get_world()
    if want not in world.get_map().name:
        client.set_timeout(180.0)
        client.load_world(want)
        time.sleep(3.0)
        client.set_timeout(10.0)
        world = client.get_world()
    world.wait_for_tick(10.0)
except RuntimeError:
    sys.exit(1)
sys.exit(0 if want in world.get_map().name else 1)
PY
}

# CARLA 0.9.16 can abort in the middle of a drive ("Pure virtual function
# called!", signal 6) while its Vulkan memory defragmenter moves a texture.
# This switches the defragmenter off. It must be in CARLA's saved Engine.ini:
# this build ignores -ini: options on the command line.
disable_vulkan_defrag() {
    python3 - <<'PY'
import os, pathlib, re
ini = pathlib.Path.home() / ".config/Epic/CarlaUE4/Saved/Config/LinuxNoEditor/Engine.ini"
text = ini.read_text(encoding="utf-8") if ini.is_file() else ""
new = re.sub(r"(?im)^[ \t]*r\.Vulkan\.EnableDefrag[ \t]*=.*\n?", "", text)
line = "r.Vulkan.EnableDefrag=0\n"
new, n = re.subn(r"(?im)^\[SystemSettings\][ \t]*\n", lambda m: m.group(0) + line, new, count=1)
if not n:
    new = new.rstrip("\n") + ("\n\n" if new.strip() else "") + "[SystemSettings]\n" + line
if new != text:
    ini.parent.mkdir(parents=True, exist_ok=True)
    tmp = ini.with_name("Engine.ini.tmp")
    tmp.write_text(new, encoding="utf-8")
    os.replace(tmp, ini)
PY
}

start_carla() {
    local log i pid
    disable_vulkan_defrag || die "Could not write CARLA's Engine.ini (crash protection)."
    mkdir -p "$ROOT/data/logs"
    log="$ROOT/data/logs/carla_$(date -u +%Y%m%dT%H%M%SZ).log"
    say "Starting a new CARLA server"
    (
        cd "$CARLA_ROOT" || exit 1
        export CUDA_VISIBLE_DEVICES=0 SDL_HINT_CUDA_DEVICE=0
        export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json
        export VK_DRIVER_FILES=/usr/share/vulkan/icd.d/nvidia_icd.json
        # setsid: the server survives closing this window. 9>&-: it must not
        # hold the study lock.
        exec setsid ./CarlaUE4.sh -carla-rpc-port="$CARLA_PORT" -RenderOffScreen \
            -quality-level=High \
            '-ini:Engine:[/Script/Engine.RendererSettings]:r.TextureStreaming=True' \
            '-ini:Engine:[/Script/Engine.RendererSettings]:r.GraphicsAdapter=0' \
            '-ini:Engine:[SystemSettings]:r.PostProcessAAQuality=4' \
            '-ini:Engine:[SystemSettings]:r.TemporalAASamples=4' \
            '-ini:Engine:[SystemSettings]:r.MaxAnisotropy=16' \
            '-ini:Engine:[SystemSettings]:r.MotionBlurQuality=0' \
            '-ini:Engine:[SystemSettings]:r.DefaultFeature.MotionBlur=0'
    ) >"$log" 2>&1 </dev/null 9>&- &
    pid=$!
    for (( i = 0; i < CARLA_START_TIMEOUT_S; i++ )); do
        port_open && break
        kill -0 "$pid" 2>/dev/null || die "CARLA stopped while starting. See $log"
        sleep 1
    done
    port_open || die "CARLA did not start within ${CARLA_START_TIMEOUT_S} s. See $log"
}

fresh_carla() {   # <map>
    stop_carla
    start_carla
    say "Loading $1"
    carla_ready "$1" || die "CARLA started but does not answer. Run this script again."
    echo "CARLA is ready."
}

scenario_map() {
    python3 -c 'import sys, yaml; print(yaml.safe_load(open(sys.argv[1]))["map"])' \
        "$ROOT/Scenarios/$1/config.yaml"
}

# finished_recording <scenario>: prints the folder of the completed recording.
finished_recording() {
    python3 - "$GROUP_DIR" "$1" <<'PY'
import json, pathlib, sys
group, scenario = pathlib.Path(sys.argv[1]), sys.argv[2]
for f in sorted(group.glob("*/recording.json")):
    m = json.loads(f.read_text(encoding="utf-8"))
    if m.get("scenario") == scenario and m.get("status") == "complete":
        print(f.parent)
        break
PY
}

# record <scenario> <how to finish>: one drive, with skip / redo / retry.
record() {
    local scenario="$1" hint="$2" old map a
    old="$(finished_recording "$scenario")"
    if [[ -n "$old" ]]; then
        say "$PARTICIPANT already has $scenario: $(basename "$old")"
        read -r -p "Enter = keep it and skip, r = record it again: " a || die "No answer."
        [[ "${a,,}" == r* ]] || return 0
        mkdir -p "$GROUP_DIR/.incomplete"
        mv "$old" "$GROUP_DIR/.incomplete/" || die "Could not set the old recording aside."
        echo "The old recording is now in $GROUP_DIR/.incomplete/"
    fi
    map="$(scenario_map "$scenario")" || die "Cannot read the $scenario config."
    while true; do
        # Load the map now, so the wait is not part of the video.
        if ! carla_ready "$map"; then
            echo "CARLA is not answering; restarting it."
            fresh_carla "$map"
        fi
        say "$PARTICIPANT: $scenario is ready"
        echo "To finish: $hint"
        read -r -p "Press Enter when the participant is ready. " _ || die "No answer."
        ( cd "$ROOT" && python3 record_scenario.py "$scenario" --participant-group "$PARTICIPANT" ) && return 0
        say "$scenario was NOT saved as complete"
        read -r -p "Enter = record it again, q = stop here: " a || die "No answer."
        [[ "${a,,}" != q* ]] || die "Stopped. Run the same script again to continue from $scenario."
    done
}
