# TF57 Tasks for Feature F57: pick the next frontier by a cost in metres

**Date Created:** 2026-12-18

The tests are written once, in TF57.5, after the behaviour has settled.
Results longer than a few lines go in `results/TF57-results.md`.

## Status

| Step | Title | Status |
|---|---|---|
| TF57.0 | The replay's metre cost uses path length | done (2026-12-18); test in TF57.5 |
| TF57.1 | Replay the kept runs; settle the constants | done (2026-12-18); the cost was changed, see the feature file |
| TF57.2 | The cost in the live scorer, behind `use_metre_cost` | done (2026-12-18); not built on the robot's install yet |
| TF57.3 | The cost's terms in the decision record and report | done (2026-12-18), the record only: the report prints no candidate scores |
| TF57.4 | Robot runs: two off, two on (needs the robot) | not done |
| TF57.5 | Tests | done (2026-12-18) for TF57.2 and TF57.3; TF57.0's test dropped, the replay now calls the live scorer |
| TF57.6 | Turn it on for the robot, or record why not; spec and notes | not done |

## TF57.0 — The replay's metre cost uses path length

**Description**: `metre_cost` in `dome_nav/decision_replay.py` takes
`dist_to_robot_m` as built with no path field, so its `L` is a straight
line. Give `metre_cost_cells` the path field when the recorded tuning has
`use_path_distance` on, as the live scorer does.

**Test**: will check, on a map with a wall between the robot and a near
frontier, that the replay's cost for that frontier uses the length round
the wall.

## TF57.1 — Replay the kept runs; settle the constants

**Description**: No robot. Run the replay on the decision files kept on the
Pi (34 on 2026-12-18, among them `thu11`, `fri01` if present, and the runs
of 2026-12-16 and 2026-12-17). For each run: jumps under `live` and under
`metre_cost`, and the goals where the two picks differ.

- Look at the three long goals of the 2026-12-08 replay that the metre cost
  did not shorten, and say why.
- Decide the clearance term: drop it, or raise `c_ref`.
- Decide `w_g` and `g_cap`.

**Bring the table and the proposed constants to the user before TF57.2.**

**Test**: none; this is a measurement. The numbers go in
`results/TF57-results.md`.

## TF57.2 — The cost in the live scorer, behind `use_metre_cost`

**Description**: In `dome_nav/frontier_explorer.py` and
`dome_nav/frontier_params.py`:

- A `use_metre_cost` field (default off) and the constants TF57.1 settled,
  as tuning fields.
- One cost function, moved from `decision_replay.py` so that the replay and
  the live scorer share it.
- With the field on, the pick is the surviving cell of lowest cost. The
  cell needs its cluster's length, which `cell_contexts` does not carry
  today.
- With the field off, nothing changes.

**Test**: will check that a near cramped frontier beats a far open one;
that a large cluster wins only within its capped bonus; that adding a far
frontier does not change the pick; and that with the field off the pick is
the same as today's on a recorded decision.

## TF57.3 — The cost's terms in the decision record and report

**Description**: The decision record's top candidates carry `score` and its
columns today. With the metre cost on they carry the cost and its three
terms in metres, and `tools/explore_report.py` prints them. Old decision
files must still load.

**Test**: will check that a record written with the field on holds the
three terms, and that the report reads a record written before this change.

## TF57.4 — Robot runs: two off, two on (needs the robot)

**Description**: Four explore runs in the same rooms, started as in
`current.md`, two with `use_metre_cost` off and two with it on (set where
the explorer runs: `notes.md`, *Check what a run really ran with*). A bag
for each. Compare from `explore_report.py`: jumps, total time, distance,
goals reached and failed, how each run ended, and by eye whether the same
rooms were found.

**The robot moves. The user runs these.**

**Test**: not feasible as a unit test; the result is the comparison table
in `results/TF57-results.md`.

## TF57.5 — Tests

**Description**: Write the tests named in TF57.0, TF57.2 and TF57.3, in
`test/`. Run with `/usr/bin/python3 -m pytest test/` on the Pi, **with no
stack up**.

**Test**: the suite passes.

## TF57.6 — Turn it on for the robot, or record why not; spec and notes

**Description**: If the gate passed, set `use_metre_cost` in
`EXPLORER_PARAMS` and `config/explorer_sim.yaml`. Either way:

- `spec.md`, *Exploration*: the scorer as it now is.
- `notes.md`: the robot's parameters.
- `design-pass1-scorer.md`: B2's row and section 4.

**Test**: `test_launch_units` will check the parameter the robot is given.
