"""Allocation helpers for groups of one recording per supported scenario."""

import json


SCENARIOS = (
    "PRACTICE",
    "CUSTOM_BLOCKED",
    "CUSTOM_DETOUR",
    "CUSTOM_NEAR_MISS",
)


def completed_scenarios(group_dir):
    completed = set()
    for recording_dir in group_dir.iterdir():
        if not recording_dir.is_dir() or recording_dir.name.startswith("."):
            continue
        manifest_path = recording_dir / "recording.json"
        if not manifest_path.is_file():
            continue
        try:
            with manifest_path.open(encoding="utf-8") as manifest_file:
                manifest = json.load(manifest_file)
        except (OSError, json.JSONDecodeError) as error:
            raise ValueError(f"Cannot read recording manifest {manifest_path}: "
                             f"{error}") from error
        if manifest.get("status") == "complete":
            scenario = manifest.get("scenario")
            if scenario not in SCENARIOS:
                raise ValueError(f"Unknown scenario in {manifest_path}: "
                                 f"{scenario!r}")
            completed.add(scenario)
    return completed


def choose_recording_group(recordings_root, scenario):
    if scenario not in SCENARIOS:
        raise ValueError(f"Unsupported scenario: {scenario}")

    groups = sorted(
        (path for path in recordings_root.glob("P[0-9][0-9]*")
         if path.is_dir() and path.name[1:].isdigit()),
        key=lambda path: int(path.name[1:]),
    )
    for group_dir in groups:
        completed = completed_scenarios(group_dir)
        if len(completed) == len(SCENARIOS):
            continue
        if scenario in completed:
            remaining = ", ".join(item for item in SCENARIOS
                                  if item not in completed)
            raise ValueError(
                f"{group_dir.name} already has a {scenario} recording. "
                f"Complete this folder first with: {remaining}"
            )
        return group_dir

    existing_numbers = {int(path.name[1:]) for path in groups}
    next_number = 1
    while next_number in existing_numbers:
        next_number += 1
    return recordings_root / f"P{next_number:02d}"
