# TF49.1 candidate pictures (2026-12-08)

Drawn for the user to choose F49's distance and pocket size. **Nothing is
chosen, and no F49 code was written.**

## What each picture shows

One sheet per map, a grid of 20 panels:

- **Rows:** near-obstacle distance `d` = 0.00 (off), 0.05, 0.10, 0.15, 0.20 m.
- **Columns:** pocket size `p` = 0 (off), 30, 60, 120 cells. Enclosed unknown
  areas up to `p` cells are filled as free floor first.
- **Colours:** red is a frontier cluster kept (10 or more cells); orange is
  a raw cluster removed by the cleanup. White is free, black occupied, grey
  unknown.
- **`n=` in each label** is the number of clusters kept.
- **Every panel also keeps only the largest free region**, as a stand-in for
  "reachable from the robot", the same as the trial script.

The steps are the same as `scratchpad/frontier_cleanup_trial.py` in the
repo. Script: `cleanup_sheets.py` in this folder.

## Sheets

| File | Map | Raw clusters | `d` 0.10, `p` 60 | `d` 0.15, `p` 60 | `d` 0.20, `p` 60 |
|---|---|---|---|---|---|
| `base2_sheet.png` | robot `base2` | 8 | 1 | 0 | 0 |
| `base3_sheet.png` | robot `base3` | 9 | 0 | 0 | 0 |
| `base4_sheet.png` | robot `base4` | 18 | 5 | 2 | 2 |
| `thu11_sheet.png` | robot `thu11` | 6 | 2 | 1 | 1 |
| `fri01_sheet.png` | robot `fri01` | 15 | 2 | 0 | 0 |

Every panel's count is in the JSON line the script prints. Run it again to
get them.

## Source and differences from the trial

- **Maps:** the saved trinary maps in `~/.dome/slam_maps/<name>.pgm`, the
  final map of each run. The trial read the last decision record's map from
  `/tmp/explore-*.decisions.jsonl`, which is no longer on this machine. So
  the raw counts differ a little from F49's table (`base4` here has 18, the
  trial 16).
- **Missing:** the sim maps `tf477off2` and `tf477on2` (on the VM). TF49.1's
  rule "keep both real frontiers on the sim maps" can't be checked here.
- **Alcoves A and B on `base4`** are marked on the "Frontier noise" page,
  whose link is not in the repo, so they are not marked on these sheets. The
  user has to find them by eye.

## What stands out, for the choice

- **On `base4` the big kept clusters at every setting are on the left**, in
  the ray-fan area at the top left. Raising `d` from 0.10 to 0.15 drops the
  rest, which may include A and B.
- **Pocket fill changes little beyond 30 cells.** The 30, 60 and 120
  columns give nearly the same count on every map.
- **`base2`, `base3` and `fri01` go to 0 clusters at `d` ≥ 0.15.** Whether
  that is right depends on whether those runs had any real frontier left.
  They ended `EXPLORED_DONE`.
