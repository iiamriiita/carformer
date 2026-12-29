import json

import pytest

from recording_groups import SCENARIOS, choose_recording_group


def mark_complete(group_dir, scenario):
    recording_dir = group_dir / f"{scenario}_20261218T000000Z"
    recording_dir.mkdir(parents=True)
    (recording_dir / "recording.json").write_text(
        json.dumps({"scenario": scenario, "status": "complete"}),
        encoding="utf-8",
    )


def test_allocates_same_group_for_distinct_scenarios(tmp_path):
    practice_group = choose_recording_group(tmp_path, "PRACTICE")
    practice_group.mkdir()
    mark_complete(practice_group, "PRACTICE")

    assert choose_recording_group(tmp_path, "CUSTOM_BLOCKED") == practice_group


def test_refuses_duplicate_scenario_until_group_is_complete(tmp_path):
    group_dir = choose_recording_group(tmp_path, "PRACTICE")
    group_dir.mkdir()
    mark_complete(group_dir, "PRACTICE")

    with pytest.raises(ValueError, match="already has a PRACTICE"):
        choose_recording_group(tmp_path, "PRACTICE")


def test_starts_next_group_after_four_scenarios(tmp_path):
    first_group = choose_recording_group(tmp_path, SCENARIOS[0])
    first_group.mkdir()
    for scenario in SCENARIOS:
        mark_complete(first_group, scenario)

    assert choose_recording_group(tmp_path, "PRACTICE") == tmp_path / "P02"
