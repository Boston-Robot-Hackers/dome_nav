# TF30 Description for Feature F30

**Date Created:** 2026-12-01

Task file name must be `TFNN-<slug>.md` where `NN` matches the feature number.

Each step is numbered `TFNN.N`, matching this file's own `TFNN` (e.g. `TF03.0`,
`TF03.1`, ...), starting at `.0`.

For each task step, add a test when feasible. If not feasible, note why.

## Status

| Step | Title | Status |
|---|---|---|
| TF30.0 | Spec update | done (2026-12-01) |
| TF30.1 | Path distance field | done (2026-12-01) |
| TF30.2 | Start cell snap and fallback | done (2026-12-01) |
| TF30.3 | The flag, and path distance in scoring | done (2026-12-01) |
| TF30.4 | Path nudge | done (2026-12-01) |
| TF30.5 | Blocked report | done (2026-12-01) |
| TF30.6 | Path length to the node | done (2026-12-01) |
| TF30.7 | Decision record and replay | done (2026-12-01) |
| TF30.8 | Timing on the Pi | done (2026-12-01) |
| TF30.9 | Test-writing pass | done (2026-12-01) |
| TF30.10 | Replay on the recorded runs | done (2026-12-01) |
| TF30.11 | Live verify | robot run `fri01` done (2026-12-04); **on by default on the robot** (owner); sim run waived (owner, 2026-12-04) |

Results of runs and measurements: `process/04-tasks/results/TF30-results.md`.

## TF30.0 — Spec update

**Description**: In `process/02-doc/spec.md`:

- *Exploration* describes `use_path_distance`: path length replaces
  straight-line distance, unreached candidates are dropped, and the goal is
  nudged along the path. Off by default.
- *Non-goals*: remove F30 from the "optimal-coverage exploration" line. F32
  stays.
- *Testability*: adds the new pure module `path_distance.py`.

**Test**: none (a doc change). Reviewed in the plan.

## TF30.1 — Path distance field

**Description**: A pure function,
`path_distance_field(map_data, map_info, robot_cell, clearance_cells,
min_clearance_cells)`.

**As built:** it is in a new module, `dome_nav/path_distance.py`, because
`frontier_explorer.py` was already 555 lines. It works in cell indices, so it
imports nothing from `frontier_explorer.py`.

- Dijkstra from the robot's cell, 8-connected. Straight steps cost 1 cell,
  diagonal steps `SQRT2`; the result is in metres.
- A cell is passable when it is free (`data == 0`) and its clearance is at
  least `min_clearance_m`. The caller passes `robot_radius`.
- A diagonal step is refused when either cell it cuts between is occupied,
  so the path never squeezes through a wall corner. Unknown side cells do
  not refuse it (changed 2026-12-01, see TF30.10).
- It returns each reached cell's distance and parent. Cells not reached are
  absent.
- A second pure function reads the path to a cell back from the parents.

**Test**:

- an open room: straight and 45° lengths are exact; an off-axis length is
  within 8.3% of the straight line. That is the limit of 8-connected steps,
  so the 5% first written here cannot hold off-axis;
- an L-shaped corridor: the distance is within 5% of the true length round
  the corner;
- a cell behind a closed wall is absent;
- a gap narrower than the robot is not passed;
- no diagonal step through a wall corner.

## TF30.2 — Start cell snap and fallback

**Description**: When the robot's cell is not passable (it is unknown,
occupied or too close to a wall on the map):

- start from the nearest passable cell within 0.3 m, and add the snap
  distance to every result;
- if there is none, return no field. The caller then uses straight-line
  distance for that decision.

The 0.3 m is a named constant.

**Test**:

- robot on a cell 0.1 m from a wall: the field starts from the snapped cell;
- robot enclosed by impassable cells for more than 0.3 m: no field;
- robot off the map: no field.

## TF30.3 — The flag, and path distance in scoring

**Description**:

- `FrontierParams` gains `use_path_distance: bool = False`, through
  `tuning_field`, so it is declared and merged with no other edits.
- `score_frontiers` computes the clearance field and the path field once per
  decision when the flag is on. The clearance field is then computed even
  when `w_clearance` is 0.
- `cell_contexts` sets `dist_to_robot_m` to the path length, and leaves out
  cells the pass did not reach.
- With no field (TF30.2 fallback), or with the flag off, everything is as
  today.
- `keep_within_dist_range` and `score_distance_to_preferred` are unchanged;
  they read `dist_to_robot_m`, which is now a path length.

**Test**:

- flag off: every pick on the existing scorer fixtures is unchanged;
- flag on, a two-room map: a frontier 1 m away through a wall loses to one
  3 m away by path;
- flag on: a frontier with no path is never picked, and when it is the only
  one the decision is *blocked*;
- fallback: no field gives the same pick as the flag off;
- `test_frontier_params.py` and `test_ros_params.py` cover the new field.

## TF30.4 — Path nudge

**Description**: With the flag on, `FrontierAlgorithm.next_goal` takes the
goal from the path to the chosen cell: the path cell `goal_inset_m` back from
the frontier cell, measured along the path.

- A path shorter than `goal_inset_m` gives the frontier cell itself, as
  `nudge_toward_robot` does today.
- With the flag off, or with no field, `nudge_toward_robot` is used.
- The blacklist stays keyed on the goal sent. `merge_tuning`'s rule
  (`blacklist_radius` above `goal_inset_m`) still holds, because the path
  goal is at most `goal_inset_m` from its frontier cell.

**Test**:

- a frontier just past a wall end: the straight-line nudge lands across the
  wall, the path nudge stays on the frontier's side;
- an open room: the path goal is within one cell of the straight-line goal;
- a short path returns the frontier cell.

## TF30.5 — Blocked report

**Description**: `frontier_diag` gains `all_cells_unreached`: the number of
large-enough clusters with no cell the path pass reached. It is reported only
when the flag is on. The count goes into the existing failure telemetry.

**Test**: a map with one reachable and one walled-off cluster reports 1; with
the flag off the key is absent.

## TF30.6 — Path length to the node

**Description**:

- `FrontierAlgorithm` keeps the path length of the goal it returned and
  exposes it through an optional hook, in the style of
  `decision_candidates()`. Algorithms without the hook give none.
- The node uses it in `goal_timeout_s` in place of the straight-line
  distance when it is present.
- `goal_sent` telemetry gains `path_m`. `dist_m` stays straight-line, so
  old and new runs compare.

**Test**:

- node test: a goal 2 m away in a straight line and 6 m by path gets a 90 s
  ceiling, not 50 s;
- no hook (`hello_world_algorithm`): the ceiling is as today and `path_m`
  is absent.

## TF30.7 — Decision record and replay

**Description**:

- `decision_record.py`: each candidate and the goal carry `path_m` when the
  flag is on. Records without it still decode.
- `decision_replay.py` gains two scorers:
  - `path_distance`: the live scorer with `use_path_distance` on;
  - `no_clearance_bonus`: the live scorer with the clearance scorer off and
    the clearance floor filter kept. It needs a way to turn the scorer off
    by itself; today both hang on `w_clearance > 0` in `build_registry`.
- The replay summary adds, for `path_distance`, how many recorded picks had
  no path from the robot.
- `explore_report.py` prints `path_m` when the row has it.

**Test**:

- a record written with the flag on round-trips `path_m`; a record from
  2026-11-30 (fixture) still decodes and replays;
- on a two-room fixture record, `path_distance` changes the pick and reports
  the recorded pick as having no path;
- `no_clearance_bonus` never picks a cell below the clearance floor, on a
  fixture where `no_clearance` does.

## TF30.8 — Timing on the Pi

**Description**: Time one full decision with the flag on, on the robot's Pi,
for a 240 × 240 map (12 × 12 m at 0.05 m) that is mostly free. Record the
median and the worst of 20 decisions here.

- Under 0.5 s: done.
- Over: run the path pass on a 0.1 m grid (every second cell), repeat the
  timing, and repeat the TF30.1 corridor test at that grid. No numpy.

**Test**: a unit test asserts only a loose bound (2 s) so it does not fail on
a busy machine; the real figure is recorded here by hand.

## TF30.9 — Test-writing pass

**Description**: Check that TF30.1–TF30.7 cover every item in F30 *Scope*.
Run the whole suite, and ruff on the changed files.

**Test**: `python3 -m pytest test/` passes.

## TF30.10 — Replay on the recorded runs

**Description**: Run `tools/explore_replay.py` on the `f41demo1` and
`f41demo3` decision files. Record here, and in TF41.8:

- how many of the 16 recorded picks had no path;
- how often `path_distance` changes the pick, and by how much;
- the `no_clearance_bonus` result for goal 7 of `f41demo3` (the one jump).

**Test**: manual; the result is recorded here. Needs no robot time.

## TF30.11 — Live verify

**Description**: Run F30's *How to Demo* in sim, then on the robot with the
flag on. Record aborts, blacklist size and goals reached for both settings.
State whether the flag should become the default.

**Test**: manual; record the result here.

**Result (2026-12-04), robot:** run `fri01`, flag on through
`EXPLORER_PARAMS`, against `thu08` and `thu11` with it off.

| | `thu08` (off) | `thu11` (off) | `fri01` (on) |
|---|---|---|---|
| Goals reached | 15 of 17 | 11 of 14 | 11 of 13 |
| Stuck | 2 | 0 | 0 |
| Aborted | 0 | 3 | 2 |
| Blacklist at the end | 0 | 0 | 0 |
| Goals sent to an unknown cell | 10 | 5 | 0 |

- A replay of `fri01`'s end with the flag off stops at the same point,
  so the flag did not end the run early.
- **Decided (owner, 2026-12-04): path distance stays the default on the
  robot.** The dataclass default stays off; the robot's launch sets it.
- Detail: `process/04-tasks/results/TF46-results.md`, *Run `fri01`* and
  *Replay of the `fri01` end*.

**Waived (owner, 2026-12-04):** the sim run of *How to Demo*. The robot
run is the evidence. Sim launches do not get the flag from
`EXPLORER_PARAMS` (not traced; the dict is the robot's).
