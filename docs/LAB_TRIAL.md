# Lab trial for the README results (one session, ~45 min)

Goal: numbers for the Results table in `README.md` (section 6). Film run 1
for the demo video (robot + RViz screen recording side by side).

## Setup

- Bins: write down which bin holds which marker before each run.
- Tray: 20 mixed parts (7 screws, 7 nuts, 6 washers), spread out, none touching.
- Same `PICK_Z` and magnet strength for all runs (record them):
  `PICK_Z = ____ m`, magnet `____ %`.
- After each run: `bash scripts/save_logs.sh` (copies the run's ROS logs to `logs/`), then copy `logs/` to
  `docs/trials/run<N>/` (the task log has the state changes with times).

## Runs

| Run | Bins rearranged? | Start time | DONE time | Parts placed | Wrong bin | Dropped (re-picked) | Missed / left on tray | Misclassified | Notes |
|---|---|---|---|---|---|---|---|---|---|
| 1 | no | | | /20 | | | | | |
| 2 | yes (swap 2 bins) | | | /20 | | | | | |
| 3 | yes (move all 3) | | | /20 | | | | | |

Misclassified: check each bin's contents at the end (a screw in the nut bin
is a classification error if the log says it was labelled a nut; a placement
error if it was labelled a screw).

## Extra checks (one each)

| Check | How | Result |
|---|---|---|
| Dropped part recovery | Lay one non-magnetic (e.g. stainless or brass) part on the tray, or run once with `magnet_strength` very low, so a pick fails | Re-detected and re-tried? |
| Tray moved mid-run | Slide the tray ~5 cm between picks | |
| Bin marker missing | Remove one type's card, press Start | ERROR message shown? |
| Workspace guard | Put a hand in the work area during a move | Arm stops? Resumes when clear? |

## From the numbers

- Classification accuracy = (parts - misclassified) / parts
- Pick success = parts picked first time / pick attempts
- Correct bin = parts in the right bin / parts placed
- Throughput = parts / (DONE time - first PICKING time) per minute
