#!/usr/bin/env bash
# Installs everything the simulator needs on a new Ubuntu 24.04 computer:
# system packages, the CARLA Python client and the CARLA 0.9.16 server.
# Safe to run again: finished steps are skipped.
#   ./setup.sh                          installs CARLA in ~/CARLA_0.9.16
#   CARLA_ROOT=/data/carla ./setup.sh   installs it somewhere else
#   CARLA_ARCHIVE=/path/CARLA_0.9.16.tar.gz ./setup.sh   uses a file you have
set -euo pipefail

CARLA_ROOT="${CARLA_ROOT:-$HOME/CARLA_0.9.16}"
CARLA_URL="https://carla-releases.s3.us-east-005.backblazeb2.com/Linux/CARLA_0.9.16.tar.gz"
CARLA_SHA256="09e3ebb28df17962f0c997e66f4b914ad5ea6f1d6a6dbbf13c9f87eb38346d57"
CARLA_ARCHIVE="${CARLA_ARCHIVE:-$HOME/CARLA_0.9.16.tar.gz}"
PACKAGES=(ffmpeg curl iproute2 libvulkan1 python3-pip python3-pygame
          python3-yaml python3-numpy python3-networkx python3-evdev)

say() { printf '\n=== %s\n' "$*"; }
die() { printf '\nERROR: %s\n' "$*" >&2; exit 1; }

say "1/4 System packages"
missing=()
for p in "${PACKAGES[@]}"; do
    dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "ok installed" || missing+=("$p")
done
if (( ${#missing[@]} )); then
    sudo apt-get update
    sudo apt-get install -y "${missing[@]}"
else
    echo "Already installed."
fi

say "2/4 CARLA Python client"
client_version() { python3 -c 'import importlib.metadata as m; print(m.version("carla"))' 2>/dev/null || true; }
if [[ "$(client_version)" == 0.9.16 ]]; then
    echo "Already installed."
else
    python3 -m pip install --user --break-system-packages carla==0.9.16
fi

say "3/4 CARLA 0.9.16 server"
if [[ -x "$CARLA_ROOT/CarlaUE4.sh" ]]; then
    echo "Already installed in $CARLA_ROOT."
else
    mkdir -p "$CARLA_ROOT"
    free_gb=$(df --output=avail -BG "$CARLA_ROOT" | tail -1 | tr -dc 0-9)
    (( free_gb >= 60 )) || die "Only $free_gb GB free; CARLA needs about 60 GB while installing."
    checksum_ok() { echo "$CARLA_SHA256  $CARLA_ARCHIVE" | sha256sum --check --status; }
    if ! { [[ -f "$CARLA_ARCHIVE" ]] && checksum_ok; }; then
        echo "Downloading 8.3 GB. If it stops, run this script again to continue."
        curl -fL --retry 5 -C - -o "$CARLA_ARCHIVE" "$CARLA_URL"
        checksum_ok || die "The download is damaged. Delete $CARLA_ARCHIVE and run this again."
    fi
    echo "Unpacking (a few minutes)"
    # CarlaUE4.sh counts as "installed", so it must only appear at the very end.
    tar -xzf "$CARLA_ARCHIVE" -C "$CARLA_ROOT" --exclude=CarlaUE4.sh
    tar -xzf "$CARLA_ARCHIVE" -C "$CARLA_ROOT" CarlaUE4.sh
    echo "You can delete $CARLA_ARCHIVE now."
fi

say "4/4 Check"
PYTHONPATH="$CARLA_ROOT/PythonAPI/carla" PYGAME_HIDE_SUPPORT_PROMPT=1 python3 -W ignore -c '
import carla, pygame, yaml, numpy, evdev
from agents.navigation.global_route_planner import GlobalRoutePlanner
print("Python packages: OK")'
if [[ -f /usr/share/vulkan/icd.d/nvidia_icd.json ]] && nvidia-smi >/dev/null 2>&1; then
    echo "NVIDIA graphics: OK"
else
    echo "WARNING: no working NVIDIA driver. Install it with: sudo ubuntu-drivers install   and restart."
fi
[[ "$CARLA_ROOT" == "$HOME/CARLA_0.9.16" ]] || echo "Add this line to ~/.bashrc:  export CARLA_ROOT=\"$CARLA_ROOT\""
say "Done. Start with: ./1_practice.sh P01"
