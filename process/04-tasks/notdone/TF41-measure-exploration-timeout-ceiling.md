# TF41 Description for Feature F41

**Date Created:** 2026-11-30

Task file name must be `TFNN-<slug>.md` where `NN` matches the feature number.

Each step is numbered `TFNN.N`, matching this file's own `TFNN` (e.g. `TF03.0`,
`TF03.1`, ...), starting at `.0`.

For each task step, add a test when feasible. If not feasible, note why.

## Status

| Step | Title | Status |
|---|---|---|
| TF41.0 | Spec update | done (2026-11-30) |
| TF41.1 | `robot_xy` on timeouts | done (2026-11-30) |
| TF41.2 | Timeout ceiling | done (2026-11-30) |
| TF41.3 | Report module and `tools/explore_report.py` | done (2026-11-30) |
| TF41.4 | Ranked candidates with score components | done (2026-11-30) |
| TF41.5 | Decision record | done (2026-11-30) |
| TF41.6 | Replay module and `tools/explore_replay.py` | done (2026-11-30) |
| TF41.7 | Test-writing pass | done (2026-11-30) |
| TF41.8 | Check the scorer hypothesis (A3) | not done |
| TF41.9 | Live verify | not done |

Results of runs and measurements: `process/04-tasks/results/TF41-results.md`.

## TF41.0 — Spec update

**Description**: In `process/02-doc/spec.md`, *Exploration*:

- *Recovery within a session* states the timeout rule: a ceiling that grows
  with goal distance, with stuck detection as the main way a goal ends.
- *Telemetry* adds the per-session decision record.
- *Testability* lists the new pure modules.

**Test**: none (a doc change). Reviewed in the plan.

## TF41.1 — `robot_xy` on timeouts

**Description**: `check_goal_timeout` in `explorer_manager_node.py` passes
`None` as the robot position. Pass the current map-frame position, as the
other `goal_result` paths do. It stays `None` only when TF is unavailable.

**Test**: node test with mocked ROS: a timed-out goal writes a `goal_result`
row whose `robot_xy` is the robot's position.

## TF41.2 — Timeout ceiling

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

**Description**: Check that TF41.1–TF41.6 cover every item in F41 *Scope*.
Add the new pure modules to `test_ros_free_modules.py`. Run the whole suite,
and ruff on the changed files.

**Test**: `python3 -m pytest test/` passes.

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

## TF41.9 — Live verify

**Description**: Run F41's *How to Demo* on the robot.

**Test**: manual; record the result here.
