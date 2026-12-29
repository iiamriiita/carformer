
#!/usr/bin/env bash
# Step 2 for each participant: records the three custom scenarios in this
# participant's counterbalanced order.   Usage: ./2_study.sh P01
source "$(dirname "$(readlink -f "$0")")/study_common.sh"
trap hold_window EXIT

ask_participant "${1:-}"
take_lock
preflight
set_order "$NUMBER"
say "$PARTICIPANT order: ${ORDER[*]}"

if [[ -z "$(finished_recording PRACTICE)" ]]; then
    echo "WARNING: $PARTICIPANT has no finished PRACTICE recording (./1_practice.sh $PARTICIPANT)."
    read -r -p "Continue anyway? [y/N] " a
    [[ "${a,,}" == y* ]] || die "Run ./1_practice.sh $PARTICIPANT first."
fi

for SCENARIO in "${ORDER[@]}"; do
    record "$SCENARIO" 'park at the arrow, wait for the "scenario is complete" message, then press K. If the time is up and the car is not parked, press K or click the green FINISH button; the round is still saved.'
done

say "$PARTICIPANT is complete. On the webpage, choose each video together with its .events.json, in this order:"
for SCENARIO in "${ORDER[@]}"; do
    DIR="$(finished_recording "$SCENARIO")"
    for VIDEO in "$DIR"/*.mp4; do
        printf '%-17s %5.0f s  %s\n' "$SCENARIO" \
            "$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$VIDEO")" "$VIDEO"
        if [[ -f "${VIDEO%.mp4}.events.json" ]]; then
            printf '%-17s %7s  %s\n' "" "events" "${VIDEO%.mp4}.events.json"
        else
            printf '%-17s %7s  %s\n' "" "" "no events file: mark the events by hand on the webpage"
        fi
    done
done
echo "Webpage: https://iiamriiita.github.io/carformer/"
