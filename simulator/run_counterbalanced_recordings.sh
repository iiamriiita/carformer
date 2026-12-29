#!/usr/bin/env bash
# Both steps in one go: practice, then the three custom scenarios.
cd "$(dirname "$(readlink -f "$0")")" || exit 1
P="${1:-}"
[[ -n "$P" ]] || read -r -p "Participant ID (P01 to P30): " P
./1_practice.sh "$P" && ./2_study.sh "$P"
