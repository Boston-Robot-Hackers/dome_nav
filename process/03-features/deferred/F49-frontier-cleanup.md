# F49 — Frontier cleanup: drop the fake frontiers before clustering

**Priority**: Low

**Date Created:** 2026-12-08

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: On the robot, most frontiers are not unexplored space. They
are leaks: places where a wall or a piece of furniture is drawn with a gap,
so free floor touches the unknown behind or inside it. This feature removes
them before frontier cells are grouped into clusters, so they are neither
goals nor dots on the map page.

## What was measured (2026-12-08)

Recorded maps from sim runs `tf477off2`, `tf477on2` and robot runs `base2`,
`base3`, `base4`. Pictures: the "Frontier noise" page (link in
`TF49-results.md` once TF49.1 is done).

- **Robot maps have 7 to 14 frontier cells per m² of free floor; sim has 2
  to 4.**
- **60 to 78% of the robot's frontier cells lie within two cells of an
  obstacle; in sim 17 to 30%.**
- **The lidar is not misconfigured:** 455 points a turn (0.79°) in every
  scan of two runs, matching the LD19's published rate. 7 to 9% of rays
  return nothing.

## The change

Before clustering:

- **Drop frontier cells within a set distance of an occupied cell.**
- **Fill enclosed unknown pockets up to a set size**, on the explorer's own
  copy of the map. The saved map and `/map` are never changed.
- **Keep only frontier cells on floor the robot can reach.**
- **The markers draw what survives**, not every cluster of
  `min_frontier_size` or more.

Offline trial (`scratchpad/frontier_cleanup_trial.py`, 0.17 m and 60 cells),
clusters of 10 or more cells, before → after:

| Run | Before | After |
|---|---|---|
| sim `tf477off2` | 7 | 2 |
| sim `tf477on2` | 3 | 2 |
| robot `base2` | 9 | 0 |
| robot `base3` | 7 | 1 |
| robot `base4` | 16 | 1 |

## Open questions

- **The distance.** At 0.17 m the trial also removes real frontiers: two
  small alcoves on `base4` (A and B on the page) and a 1.5 m edge beside B
  with no wall drawn. Choose it on pictures, with the user.
- **Narrow openings lose their frontier.** Every cell of a gap under about
  twice the distance is near an obstacle. With F47 deferred nothing drives
  there, but the record that something lies beyond is lost. Accept, or keep
  such cells in a separate list?
- **Overlap with `keep_clearance_floor`**, which already refuses goals too
  near a wall, after clustering. Does it become redundant, and do the two
  distances agree?
- **What the map page shows.** dome_viz F08 draws `/explore/markers`; fewer
  dots there is the point, but say so in that feature.
- **Shared with F48?** The map builder's door rule fails on the same wall
  gaps (`base1`).

## Out of scope

- Changing slam's settings or the lidar driver.
- MRTSP scoring and look-ahead ordering (the 2026-12-07 note on
  `frontier_exploration_ros2`); its bilateral smoothing was tried and did
  not help on these maps.
- Making the sim drop rays as the real lidar does.

## How to Demo

**Setup**: the decision records of runs `base2`, `base3` and `base4` (on the
VM; copies were in the robot's `/tmp`). No robot needed for steps 1 and 2.

**Steps**:
1. Replay the three runs with the cleanup off and on.
2. Compare the frontier pictures and the list of goals that change.
3. One robot run with the cleanup on, watching the map page.

**Expected output**: on the recorded maps, no frontier cluster wraps a piece
of furniture or sits along a solid wall; alcoves A and B on `base4` keep
theirs. On the robot, the dots on the map page are places a person would
agree are unexplored.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
