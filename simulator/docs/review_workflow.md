# Review workflow — bag → store → viewer, on all three environments

Operational runbook. Architecture and rationale: `docs/viewer_architecture.html`.
Store format: `docs/session_store.md`. One terminal is enough everywhere:
build first, then launch the viewer in the same terminal (it blocks; Ctrl+C
stops it — nothing else needs the terminal once the store is built).

> **Status note:** until the `feat(store)`/`feat(review)` work is pushed to
> origin/main and pulled, these commands only work in the `edd-clean` clone
> on the laptop. After push+pull they work identically in ANY clone —
> nothing below is clone-specific except the path you `cd` into.

---

## The invariant recipe (identical everywhere)

```
0. once per machine:  pip install -r sensor_receiving_wsl/postprocessing/edd_store/requirements.txt
1. once per session:  session_config.yaml at the SESSION folder (beside the bag folders)
2. per bag:           build 7 groups  →  ends VALIDATION PASS
3. per bag:           selftest        →  ends "OK frame is JPEG"
4. view:              run_viewer.py --data-root <folder that CONTAINS data_check>
```

Only two paths ever change between environments: where the bag is
(`<bag>`), and where stores live (`--out` root = `--data-root`\data_check).
No code changes, ever. Raw bag folders are never written to; the only file
added to the raw area is `session_config.yaml` at session level.

**The clone's name and location are irrelevant** — `edd-clean`,
`emotion-detection-dataset`, or whatever a colleague called their checkout.
Every command below is "cd into *your* clone's
`sensor_receiving_wsl/postprocessing`, then run" — nothing in the system
looks upward past the repo root, and the viewer finds `edd_store` as its
sibling inside whichever clone it runs from. The concrete Windows paths in
section A are Vanchha's machine, shown as an example, not a requirement.

`session_config.yaml` template:

```yaml
session: <Participant_SessionName>
participant: <name>
date: YYYY-MM-DD
bags:
  <bag folder name>:
    quadrant: PVHA | PVLA | NVHA | NVLA | BASELINE
    # aborted: true        # for false starts
    # note: "free text"
```

The build refuses bags with no entry — quadrant identity is never inferred
from folder names.

---

## A · Laptop (Windows, VS Code PowerShell)

Clone: `C:\...\Emotion Detection\edd-clean` (later: your main clone
`emotion-detection-dataset`, same relative paths). Venv:
`emotion-detection-dataset\.venv`.

```powershell
& "C:\Users\chandrayan\Desktop\Projects\Emotion Detection\emotion-detection-dataset\.venv\Scripts\Activate.ps1"
cd "C:\Users\chandrayan\Desktop\Projects\Emotion Detection\edd-clean\sensor_receiving_wsl\postprocessing"

$bag  = "<path to the bag folder>"
$out  = "C:\Users\chandrayan\Desktop\Projects\Emotion Detection\data_check"   # store root
foreach ($g in "shimmer","eeg","misc","frames","luminance","derived","assemble") {
  Write-Host "=== $g ===" -ForegroundColor Cyan
  python -m edd_store.build $bag --out $out --group $g
  if ($LASTEXITCODE -ne 0) { Write-Host "FAILED at $g" -ForegroundColor Red; break }
}
python -m edd_store.selftest "$out\<session>\<bag folder name>"

cd review
python run_viewer.py --data-root "C:\Users\chandrayan\Desktop\Projects\Emotion Detection"
# browser: http://127.0.0.1:5006     Ctrl+C to stop
```

## B · External hard disk (self-contained, take-home)

Disk layout: bags under `D:\Emotion_Dataset_Vanchha\<session>\`, stores under
`D:\data_check\`. Baseline + review notes live inside the store → they travel
with the disk. Works on any machine with the repo cloned (step 0 once).

```powershell
& "<venv>\Scripts\Activate.ps1"
cd "<clone>\sensor_receiving_wsl\postprocessing"

$bag = "D:\Emotion_Dataset_Vanchha\<session>\<bag folder>"
foreach ($g in "shimmer","eeg","misc","frames","luminance","derived","assemble") {
  Write-Host "=== $g ===" -ForegroundColor Cyan
  python -m edd_store.build $bag --out "D:\data_check" --group $g
  if ($LASTEXITCODE -ne 0) { Write-Host "FAILED at $g" -ForegroundColor Red; break }
}
python -m edd_store.selftest "D:\data_check\<session>\<bag folder>"

cd review
python run_viewer.py --data-root "D:\"
```

Store built on another machine, bag now on this disk (or vice versa)? Don't
rebuild — relink (matches by size+checksum, a wrong file is never accepted):

```powershell
python -m edd_store.relink "D:\data_check" --search "D:\Emotion_Dataset_Vanchha"
```

## C · Linux workstation (records the bags)

Clone: `~/emotion-detection-dataset` (adjust if cloned elsewhere). Bags are
recorded into `<repo>/data/bags/<bag folder>/`. WSL/workstation pins
numpy 1.x — supported, but run selftest once before trusting the first
store built here.

```bash
cd ~/emotion-detection-dataset/sensor_receiving_wsl/postprocessing
pip3 install -r edd_store/requirements.txt          # once

# session_config.yaml lives beside the bag folders:
nano ~/emotion-detection-dataset/data/bags/session_config.yaml

BAG=~/emotion-detection-dataset/data/bags/<bag folder>
OUT=~/emotion-detection-dataset/data/data_check
for g in shimmer eeg misc frames luminance derived assemble; do
  echo "=== $g ===" && python3 -m edd_store.build "$BAG" --out "$OUT" --group $g || break
done
python3 -m edd_store.selftest "$OUT/<session>/<bag folder>"

cd review
python3 run_viewer.py --data-root ~/emotion-detection-dataset/data
# on the workstation's own browser: http://127.0.0.1:5006
# from the laptop instead:  add  --host 0.0.0.0  and open http://<server-ip>:5006
```

Note on `--data-root` here: it must be the folder **containing** `data_check`
— with `OUT` as above that is `<repo>/data`.

### Moving a session from the workstation to laptop/disk

The store is small (60–100 MB/bag); the bag is the heavy part.

1. Copy the session's bag folders + `session_config.yaml` to
   `D:\Emotion_Dataset_Vanchha\<session>\` (or copy only the store if you
   don't need camera frames).
2. Copy the store folders to the destination's `data_check\<session>\`.
3. On the destination:
   `python -m edd_store.relink "<data_check root>" --search "<where the bags are>"`
4. View as in A or B.

A store without its bag still works fully except camera tiles (greyed, with
"bag not present" — nothing crashes).

---

## Checkpoints & failure map

| Step | Success looks like | If not |
|---|---|---|
| build (assemble) | every row `OK`, `VALIDATION PASS` | read `build_report.txt` in the store folder; send to data-processing chat |
| build start | — | `no session_config.yaml beside <bag>` → yaml missing at session level · `expected exactly one .mcap` → wrong folder |
| selftest | `bag_ok=True`, `OK frame is JPEG` | `bag mismatch or missing` → incomplete copy or moved bag → relink |
| viewer start | prints data root + port | import error → venv not activated / step 0 skipped |
| first open | baseline gate: tiles greyed, camera plays | pick a calm region **≥ 60 s** (shorter ⇒ `baseline_too_few_beats` on HR-vs-baseline) |

Triage: numbers/masks/timestamps/build → data-processing chat ·
rendering/tiles/interaction → UI chat · recording-time behaviour
(annotations, compression, camera topics) → Julia / Aryan.

**Never enable rosbag2 compression** until the viewer supports it — the
frame index stores raw byte offsets and the viewer hard-refuses compressed
bags (`chunk_compression != "none"`).
