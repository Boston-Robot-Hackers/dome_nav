# TF41 results

Run results and measurements for `TF41-measure-exploration-timeout-ceiling.md`, by step.

## TF41.7 — Test-writing pass

**Result 2026-11-30:** 372 passed (330 before F41, 42 new). Ruff clean on the
new files; the existing files keep only their earlier findings.

## TF41.8 — Check the scorer hypothesis (A3)

**Partial result 2026-11-30 (robot, `f41demo1`):** one run, 200 s, 7 goals,
cut short by a network outage (I19). Too small to settle the hypothesis.

- **Timeouts:** 1 of 6 finished goals (goal 2, at its 49.9 s ceiling, still
  1.3 m short). The 11-24 run had 8 of 17 at the fixed 25 s.
- **Goals running past 25 s:** four (1, 2, 3, 5). Goal 3 was *reached* at
  27.4 s, which the old rule would have cut.
- **Jumps 0, revisits 0.** The farthest goal was 3.95 m.
- **Replay:** live reproduces 7 of 7. `no_clearance` changes 6 of 7 picks,
  mean distance −0.28 m. `metre_cost` changes 7 of 7, mean −1.59 m.
- **Reading:** clearance does change most picks, but only slightly; with no
  jumps there is nothing yet for it to have caused. **Hypothesis not shown,
  not ruled out.** Needs a longer run in a larger area.
- **Seen on the way:** goal 5 ended `stuck` 0.06 m from its goal, and during
  goal 6 the robot did not move at all for 20.8 s. Neither is a scorer fault.

**Second partial result 2026-11-30 (robot, `f41demo3`):** one run, 179 s,
9 goals, ended `NO_TARGETS_BLOCKED` after three aborts in a row (`wedged`).
Still short, but it has the first jump.

- **Timeouts:** none. 6 reached, 3 aborted.
- **Goals running past 25 s:** goal 2 *reached* at 25.7 s and goal 3 at
  48.6 s; the old rule would have cut both.
- **Jumps 1, revisits 0.** Goal 7 was 5.79 m away.
- **Replay:** live reproduces 9 of 9. `no_clearance` changes 9 of 9 picks,
  mean distance -0.57 m. `metre_cost` changes 9 of 9, mean -1.77 m.
- **The jump is clearance-caused in replay:** for goal 7, `no_clearance`
  picks a goal 2.27 m away (-3.52 m) and `metre_cost` one 0.38 m away
  (-5.41 m). On the other eight goals `no_clearance` moves the pick by
  -1.28 to +1.22 m.
- **Reading:** the one jump seen so far supports the section 3 hypothesis.
  **One case; not yet settled.**
- **Aborts are not a scorer fault:** goals 7, 8 and 9 all failed with planner
  error 205, *"Start occupied"*, at robot pose (-3.31, 1.54). Goal 7 aborted
  mid-route after 33.8 s; 8 and 9 were refused at once. This is the I17 /
  F29 start-wedge pattern.
- **Goal 3 was slow because of CPU load:** the planner reported *"Costmap
  timed out waiting for update"* and ran at 1 Hz, action ACKs timed out, and
  a spin recovery ran out of time. These line up with the loopback bursts
  recorded in I19.

**Third result 2026-12-01 (robot, `f41full2`):** one run, 408 s, 15 goals,
ended `NO_TARGETS_BLOCKED` (`wedged`) at a low barrier the lidar does not see.
The longest run so far, but cut short again.

- **Outcome:** 9 reached, 5 aborted, 1 timeout. Speeds 0.02–0.15 m/s.
- **Timeouts:** 1 of 15 (goal 11, at its 58.8 s ceiling, 0.7 m short).
- **Goals reached after 25 s:** four (2, 4, 6, 7); the old rule would have
  cut them.
- **Jumps 3, revisits 2.** Goals 4, 9 and 13, at 4.17, 6.82 and 6.51 m.
- **Replay:** live reproduces 15 of 15.

| Goal | Live | `no_clearance` | `no_clearance_bonus` | `metre_cost` | `path_distance` |
|---|---|---|---|---|---|
| 4 | 4.17 m | 2.01 | 2.01 | 0.87 | 4.38 |
| 9 | 6.82 m | 1.77 | 1.57 | 0.21 | 0.28 |
| 13 | 6.51 m | 2.45 | 0.86 | 0.83 | 1.26 |

- **All three jumps are clearance-caused in replay.** Without the clearance
  bonus each pick is 0.9–2.5 m away. With the one jump in `f41demo3`, that is
  4 of 4. **The section 3 hypothesis holds on the data so far.**
- **Without clearance the pick sits at 2.0 m on 11 of 15 goals:** that is
  `preferred_goal_distance`, not the nearest frontier (0.5–1.8 m away).
- **`metre_cost` picks inside Nav2's 0.5 m goal tolerance on 6 of 15 goals**
  (0.20–0.47 m), the loop-in-place case. `path_distance` does once (goal 9,
  0.28 m). The minimum distance must be tested on the inset goal.
- **Two of the three jumps failed.** Goal 9 ended *"Failed to make progress"*
  then *"Start occupied"* after 81 s; goals 10 and 11 retried the same
  frontier. Goal 13 ended at the barrier.
- **The ending is not a scorer fault:** goals 13–15 failed with planner
  error 205, *"Start occupied"*, at (-2.15, 2.43). The user saw the robot
  against a low barrier, wheels spinning (F37, I17 / F29).

## TF41.9 — Live verify

**Partial result 2026-11-30 (robot, `f41demo1`):** every *Expected output*
item was met on the one short run above: the 11-24 report gives 4 reached,
8 timeout, 2 aborted, 3 stuck; a `.decisions.jsonl` file was written; goals
moving after 25 s were kept; the timed-out goal has a `robot_xy`; the live
scorer reproduces every pick. The jump column held no flags (no jumps).
Left open until a full-length run confirms it.

**Second partial result 2026-11-30 (robot, `f41demo3`):** every *Expected
output* item met again: a `.decisions.jsonl` file was written; goals 2 and 3
were kept past 25 s and reached; the live scorer reproduces 9 of 9 picks; the
jump column flagged goal 7. The run ended early (wedged), so it is still not
full-length.

**Third result 2026-12-01 (robot, `f41full2`):** every *Expected output* item
met on a 15-goal run: the `.decisions.jsonl` file was written; four goals
were kept past 25 s and reached; the timed-out goal has a `robot_xy`; the
live scorer reproduces 15 of 15 picks; the jump column flagged goals 4, 9
and 13. The run ended wedged after 408 s, so it is still not full-length.
