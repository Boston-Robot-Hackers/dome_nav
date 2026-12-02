# TF30 results

Run results and measurements for `TF30-path-distance-frontier-ranking.md`, by step.

## TF30.8 — Timing on the Pi

**Result 2026-12-01 (this Pi, load average 0.5, nothing else running):**
20 decisions on a 240 × 240 map with 52,900 free cells, robot tuning.

| | median | worst |
|---|---|---|
| flag off | 0.295 s | 0.298 s |
| flag on | 0.423 s | 0.427 s |

Under the 0.5 s budget, so no coarse grid. The path pass adds about 0.13 s.
**Not measured under exploration load;** the 11-24 run had a load average of
6.7, and a decision will be slower then.

## TF30.9 — Test-writing pass

**Result 2026-12-01:** 411 passed (372 before F30, 39 new), with the four
live-stack tests in `test_map_validation.py` deselected. Ruff clean on the new
files; the existing files keep only their earlier findings. `colcon build`
done.

**Seen once:** two runs in a row reported *1 failed, 410 passed* just after
the diagonal-rule change, without the test's name captured. Eight later runs
all passed. Not identified.

## TF30.10 — Replay on the recorded runs

**Result 2026-12-01:**

| Run | Decisions | No path | `path_distance` changes pick | Mean change |
|---|---|---|---|---|
| `f41demo1` | 7 | 1 | 6 | −0.08 m |
| `f41demo3` | 9 | 1 | 7 | 0.00 m |

- **A first version had 7 picks with no path, 3 of them reached by the
  robot.** Five came from the diagonal rule as first written (both side cells
  passable). Free space at range is thin diagonal streaks along lidar rays,
  with unscanned cells between them, and the rule cut the streaks apart. The
  rule now refuses a diagonal only past an *occupied* cell. A test covers it.
- **Two picks still have no path:** goal 1 of each run, on the first map of
  the session (about 2,000 free cells). Each needs one unknown cell crossed.
  The robot reached one of the two (`f41demo3` goal 1).
- With the flag on, replay picks a nearer goal for those two (1.03 m and
  1.39 m away). The far frontier is put off, not lost: it is still a frontier
  on the next map.
- **Unknown stays impassable.** An unknown cell is one no scan has covered,
  so nothing is known about it. Nav2's planner does plan through unknown
  (`allow_unknown: true`, `nav2_params_explore_real.yaml:240`), so this pass
  is stricter than the planner.
- **Changed picks are small moves.** Most are the same frontier with the goal
  inset along the path. The mean change is under 0.1 m.
- **Goal 7 of `f41demo3` (the jump):** its pick is 6.09 m away in a straight
  line and 8.83 m by path. With path distance on, the pick is still 6.20 m
  away. **Path distance does not remove the jump; clearance causes it.**
  `no_clearance_bonus` picks a goal 2.45 m away, against 2.27 m for
  `no_clearance`. Over both runs the two agree to within 0.2 m on every goal.
