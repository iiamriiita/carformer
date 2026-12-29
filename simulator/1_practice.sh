#!/usr/bin/env bash
# Step 1 for each participant: restarts CARLA, checks the computer, and records
# the PRACTICE drive.   Usage: ./1_practice.sh P01
source "$(dirname "$(readlink -f "$0")")/study_common.sh"
trap hold_window EXIT

ask_participant "${1:-}"
take_lock
preflight
fresh_carla "$(scenario_map PRACTICE)"
record PRACTICE "drive the lap, park, wait for the chime, then drive off."

say "$PARTICIPANT: practice done. Next: ./2_study.sh $PARTICIPANT"
