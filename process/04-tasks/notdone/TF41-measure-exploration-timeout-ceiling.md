# TF41 Description for Feature F41

**Date Created:** 2026-11-30

Task file name must be `TFNN-<slug>.md` where `NN` matches the feature number.

Each step is numbered `TFNN.N`, matching this file's own `TFNN` (e.g. `TF03.0`,
`TF03.1`, ...), starting at `.0`.

For each task step, add a test when feasible. If not feasible, note why.

## TF41.0 — Spec update

**Status**: done (2026-11-30)

**Description**: In `process/02-doc/spec.md`, *Exploration*:

- *Recovery within a session* states the timeout rule: a ceiling that grows
  with goal distance, with stuck detection as the main way a goal ends.
- *Telemetry* adds the per-session decision record.
- *Testability* lists the new pure modules.

**Test**: none (a doc change). Reviewed in the plan.

## TF41.1 — `robot_xy` on timeouts

**Status**: done (2026-11-30)

**Description**: `check_goal_timeout` in `explorer_manager_node.py` passes
`None` as the robot position. Pass the current map-frame position, as the
other `goal_result` paths do. It stays `None` only when TF is unavailable.

**Test**: node test with mocked ROS: a timed-out goal writes a `goal_result`
row whose `robot_xy` is the robot's position.

## TF41.2 — Timeout ceiling

**Status**: done (2026-11-30)

**Description**: Add a pure function, `goal_timeout_s(dist_m) -> float`,
returning `30 + dist_m / 0.1`. The two constants are named, next to the
existing `STUCK_*` constants.

The node computes the timeout once when the goal is sent, from the
straight-line distance already logged as `dist_m`, and `check_goal_timeout`
uses it. `goal_sent` telemetry gains `timeout_s`. `GOAL_TIMEOUT_S` is removed.

**Test**:

- the formula at 0, 2 and 4.8 m (30, 50, 78 s);
- node test: a goal 3 m away is not abandoned at 26 s, and is at 61 s;
- the stuck detector still ends a goal with no progress at 20 s.

## TF41.3 — Report module and `tools/explore_report.py`

**Status**: done (2026-11-30)

**Description**: A ROS-free module, `dome_nav/explore_report.py`:

- read a telemetry JSONL file into goal rows, pairing each `goal_sent` with
  its `goal_result`;
- per goal: number, distance, status, elapsed time, robot position, speed
  (distance moved ÷ elapsed, when both positions are known);
- **revisit** flag: within 1 m of an earlier goal, two or more goals back;
- **jump** flag, from the decision record when one exists (TF41.5): over 4 m
  from the previous goal while a candidate within 2 m was recorded. Blank
  when there is no record;
- session summary: time, goals by status, jumps, revisits, outcome.

`tools/explore_report.py` is a thin wrapper that prints the table.

**Test**: fixture JSONL files with known revisits, a missing `goal_result`
(session cut short) and `null` positions. One fixture is a trimmed copy of the
11-24 run; the counts must be 4 reached, 8 timeout, 2 aborted, 3 stuck.

## TF41.4 — Ranked candidates with score components

**Status**: done (2026-11-30)

**Description**: In `frontier_explorer.py`, add a pure function beside
`select_cell` that returns the best `n` surviving cells, each with its world
position, total cost and per-scorer raw and normalised values.

`select_cell` keeps its behaviour. The two must agree: the first ranked cell
is `select_cell`'s pick.

`FrontierAlgorithm` keeps the last ranking and exposes it through an optional
hook, `decision_candidates()`, in the style of `telemetry_extra`. Algorithms
without the hook produce a record with no candidates.

**Test**:

- the top-ranked cell equals `select_cell`'s pick on the existing scorer
  fixtures;
- the components sum to the total;
- `hello_world_algorithm` (no hook) still runs.

## TF41.5 — Decision record

**Status**: done (2026-11-30)

**Description**: A ROS-free module, `dome_nav/decision_record.py`:

- `encode` and `decode` one decision: the grid (zlib, base64), `MapInfo`,
  robot position, blacklist, start position, the tuning values, the goal
  sent, and the candidates from TF41.4;
- a writer that appends one JSON line per decision to
  `<telemetry name>.decisions.jsonl`, next to the telemetry file.

The node writes one record at each `goal_sent`. A write failure logs a
warning and never stops exploration.

**Test**:

- encode then decode returns the same grid, `MapInfo` and values;
- a 240 × 240 grid encodes to under 20 kB;
- node test: one record per goal sent; a failing writer does not raise.

## TF41.6 — Replay module and `tools/explore_replay.py`

**Status**: done (2026-11-30)

**Description**: A ROS-free module, `dome_nav/decision_replay.py`:

- rebuild an `ExplorationContext` from a decoded record and run a scorer on
  it;
- three scorers: the live pipeline, the live pipeline with `w_clearance` 0,
  and the B2 metre cost
  `J = L + 1.0 * max(0, 0.4 - c) - 0.5 * min(g, 2.0)` with straight-line
  distance for `L`;
- per decision: whether the pick changed, and the change in distance from
  the robot;
- a summary per scorer.

The B2 cost lives in the replay module only. It is not wired into the
explorer.

`tools/explore_replay.py` is a thin wrapper that prints the summary.

**Test**:

- replaying a record with the live scorer gives the recorded pick;
- the design note's section 3 example (A at 2.3 m and tight, B at 7 m and
  open): the live scorer picks B, and both alternatives pick A;
- adding a far frontier does not change the B2 pick.

## TF41.7 — Test-writing pass

**Status**: done (2026-11-30)

**Description**: Check that TF41.1–TF41.6 cover every item in F41 *Scope*.
Add the new pure modules to `test_ros_free_modules.py`. Run the whole suite,
and ruff on the changed files.

**Test**: `python3 -m pytest test/` passes.

**Result 2026-11-30:** 372 passed (330 before F41, 42 new). Ruff clean on the
new files; the existing files keep only their earlier findings.

## Notes from the build (2026-11-30)

- **TF41.4:** `select_cell` now calls `score_cells`, which keeps every
  survivor's cost and per-scorer columns; picks are unchanged. Candidates are
  spaced at least 0.5 m apart, so the five are distinct frontiers and not five
  cells of the winner.
- **TF41.5:** the record also stores `nearest_candidate_m`, which the jump flag
  needs. A 240 × 240 test map encodes well under 20 kB.
- **TF41.6:** the `no_clearance` scorer also drops the clearance floor filter,
  because that filter is only active with a clearance weight.
- **The 11-24 report** finds 4 revisits (goals 13, 14, 16, 17) and no
  jumps (none can be flagged without a decision record).

## TF41.8 — Check the scorer hypothesis (A3)

**Status**: not done

**Description**: Run one or more exploration sessions with F41 built (sim
first, then the robot). Run the report and the replay on them. Record in this
file:

- timeouts before and after the ceiling;
- jumps and revisits;
- how often `w_clearance` 0 and the B2 cost change the pick, and by how much.

State whether the design note's section 3 hypothesis holds. **If replay shows
no jumps caused by clearance, B2 is reworked before it is built** (design
note, A3).

**Test**: manual; the result is recorded here and in the design note.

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

**Status**: not done

**Description**: Run F41's *How to Demo* on the robot.

**Test**: manual; record the result here.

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
