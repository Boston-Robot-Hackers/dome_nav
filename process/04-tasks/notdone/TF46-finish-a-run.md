# TF46 Finish a run: stop the start-occupied wedge, scorer stage R (F46)

**Date Created:** 2026-12-02

## Status

| Step | Title | Status |
|---|---|---|
| TF46.0 | Confirm how footprint clearing behaves | done (2026-12-02); plan revised |
| TF46.1 | Turn it on in the explore parameter files | done (2026-12-02) |
| TF46.1a | Explorer waits for a fresh map after start-occupied | done (2026-12-02) |
| TF46.2 | Record what the stall needs | done (2026-12-02) |
| TF46.3 | Tests | done (2026-12-02) |
| TF46.4 | Spec, notes, design note | done (2026-12-02) |
| TF46.5 | Two robot runs: the stage R gate | not done |
| TF46.6 | Write up the stall (I21) | partly done (2026-12-02, run `diag2`) |
| TF46.7 | Widen the costmap inflation | tried (run `diag4`): no gain; value not settled |
| TF46.8 | Close the MPPI critic gap and test it | threshold 0.5 and upstream values in; runs `diag6`, `wed03`: no open-floor stall. Remaining values not settled |
| TF46.9 | Keep explore goals off walls | `clearance_margin_m` 0.05 → 0.20; run `wed03` had goals 0.25 and 0.29 m from a wall. Check in TF46.12 |
| TF46.10 | Minimum distance from robot to goal | done (2026-12-03): `min_goal_dist_m` 0.6 on the robot; live check in TF46.13 |
| TF46.11 | Keep the planner out of gaps the controller refuses | `cost_travel_multiplier` 1.0 → 3.0 (2026-12-03), a first guess; live check in TF46.13 |
| TF46.12 | Check the clearance floor; record it in telemetry | done (2026-12-03): floor now measured at the goal; live check in TF46.13 |
| TF46.13 | Next robot run, with the full bag on the robot | run `thu08` done (2026-12-03): 15 of 17 reached, ended `NO_TARGETS_BLOCKED` with 8 large clusters left that the 0.37 m floor refuses, none a door; stuck goals 12 and 13 not looked into |
| TF46.14 | Say why no goal was found; end as done when only the floor refuses | done (2026-12-03); live check in the next robot run |

## TF46.0 — Confirm how footprint clearing behaves

**Description**: Before changing a parameter file, establish from the Nav2
Kilted source or documentation, and then in Gazebo:

- the default of `restore_cleared_footprint`;
- whether the cleared area is the footprint only, so that an obstacle just
  outside it still inflates over the robot's cell;
- that a robot placed with a mapped obstacle inside its footprint gets a
  plan, where today it gets *"Start occupied"*.

If it does not behave as F46 assumes, stop and report before TF46.1.

**Test**: a Gazebo check, recorded in
`process/04-tasks/results/TF46-results.md`. Not automated: it needs Nav2.

## TF46.1 — Turn it on in the explore parameter files

**Description**: Add `footprint_clearing_enabled: true` (and
`restore_cleared_footprint` set explicitly) to the global costmap's static
layer in `nav2_params_explore_real.yaml`, `nav2_params_explore_real_mini.yaml`
and `nav2_params_explore_sim.yaml`, each with a comment giving the reason.
The non-explore files (`nav2_params_real.yaml`,
`nav2_params_localization_real.yaml`) are left alone: I13 says they are not
migrated to Kilted.

**Test will check** (`test/test_nav2_params.py`): each explore file's global
static layer has both keys with the agreed values.

## TF46.1a — Explorer waits for a fresh map after start-occupied

**Description**: Added after TF46.0 showed the cleared patch moves only on
a map update. On a start-occupied abort the explorer records the map count
and sends no goal until a later map has arrived and `FRESH_MAP_SETTLE_S`
(3 s) has passed, or `FRESH_MAP_WAIT_MAX_S` (15 s) is up. It emits
`start_occupied_wait`. No wait is begun when the abort ends the session as
wedged.

**Test will check**: a start-occupied abort begins a wait and emits the
event; another planner error does not; no goal is sent while waiting; one
is sent once a newer map has settled; a map that has just arrived, or one
from before the abort, does not end the wait; the wait gives up after its
maximum with a warning; the wedge stop begins no wait; a new session clears
a pending wait.

## TF46.2 — Record what the stall needs

**Description**: The bag recipe in `notes.md` lacks the controller's own
output. Add `/cmd_vel_nav` and `/collision_monitor_state` to it, and find
how to pass a debug log level for `controller_server` through the dome2
launch (open since the diagnostic run was planned). No code change in
`dome_nav` is expected; if the launch needs one, say so before making it.

**Test**: none; a recipe. Checked by using it in TF46.5.

## TF46.3 — Tests

**Description**: The parameter-file test of TF46.1. Run
`python3 -m pytest test/ -m "not manual"`.

## TF46.4 — Spec, notes, design note

**Description**: `spec.md` (the *Precondition* line on starting 0.2 m from
obstacles, and the costmap description); `notes.md` (*Bug 2*, the bag
recipe); `tunable_parameters.md`; stage R in `design-pass1-scorer.md`; I17
and I21.

**Test**: none; documentation.

## TF46.5 — Two robot runs: the stage R gate

**Description**: F46's *How to Demo*, twice, with the TF46.2 bag. Record
for each run: how it ended, any *"Start occupied"*, any stall with its
times, and the report. **The gate passes if both runs end without operator
help,** explored or blocked-and-explained. If a run is ended by the stall
of cause 2, the gate does not pass and the result says so.

**Test**: manual; results in the results file.

## TF46.6 — Write up the stall (I21)

**Description**: From the TF46.5 bags: which node first produced the zero
command, what the controller logged, and what the local costmap looked like
along the path ahead. Put the finding in I21 with a proposed fix. The fix
itself is a later feature.

**Test**: none; an analysis.

## TF46.7 — Widen the costmap inflation

**Description**: Run `diag2` showed the robot planning and driving inside
the inflation band, because the band is 3 cm wide in the global costmap
and 8 cm in the local one (`TF46-results.md`, *Run `diag2`*). Raise
`inflation_radius` on both costmaps of `nav2_params_explore_real.yaml` so
that cost falls off gradually, **starting from radius 0.5 m and
`cost_scaling_factor` 4.0**.

- **Only the real file changes.** The sim file already has 0.7 m on both
  costmaps and the mini file 0.4 m local, 0.7 m global, so neither has the
  narrow band, and a Gazebo run would not test the new values.
- One robot run with the TF46.2 bag, compared with `diag2` on: share of
  time inside the band, closest approach to a wall, controller stalls, and
  whether doorways are still crossed. The radius was once cut from 0.7 to
  0.2 *"to open up space near walls/doorways"*.

**Test**: once the run has settled the values, `test_nav2_params.py`
checks that each explore file's inflation radius exceeds its robot radius
by a set margin on both costmaps. The run is manual, results in the
results file.

## TF46.8 — Close the MPPI critic gap and test it

**Description**: `PathFollowCritic.threshold_to_consider` 1.4 → 0.5 in
`nav2_params_explore_real.yaml`, to meet `GoalCritic`'s 0.5
(`TF46-results.md`, *The critic thresholds*). Then establish by
experiment, not by an explore run, what makes the robot stall:

- `scratchpad/critic_band_test.py`: straight legs of 1.0–1.4 m from a
  standstill, at 1.4 and at 0.5, on open floor and beside a wall (centre
  about 0.4 m from it).
- From the result, decide the remaining values: inflation radius, the
  planner's `cost_travel_multiplier`, `CostCritic.near_collision_cost`.

**Test**: once the values are settled, `test_nav2_params.py` checks that
each explore file has the two thresholds equal. The experiment is manual,
results in the results file.

- **Added 2026-12-02:** the deviations from upstream with no recorded
  reason were put back (`process/02-doc/nav2-params-vs-upstream.md`):
  reverse speed, `PathAngleCritic` and `PathFollowCritic` offsets,
  `PathAlignCritic` weight, local costmap size, smoother acceleration.
  Check with the wall legs against the earlier 0.5 pass.

### TF46.9 Keep explore goals off walls

- Run `diag6`: the two failed goals were the two placed within 0.21 m of
  a mapped wall; every goal 0.37 m or more away was reached (results file).
- **`clearance_margin_m` 0.05 → 0.20** on the robot
  (`launch_units.EXPLORER_PARAMS`, `robot_explore.launch.py`), so the
  floor is 0.37 m. Sim and the dataclass default stay at 0.05.
- Cost: a passage under 0.74 m wide yields no goal inside it.

**Test**: a robot run; then `test_launch_units.py` pins the floor above
the collision monitor's hold distance once the value settles.

### TF46.10 Minimum distance from robot to goal

- Run `wed03`: 20 of 33 goals lay 0.22–0.43 m from the robot, inside the
  0.5 m `xy_goal_tolerance`. Nav2 reported success without moving and the
  explorer chose the same frontier again (results file).
- **A goal closer to the robot than the goal tolerance must not be sent.**
  Drop the candidate, or move the goal out; decide when reading
  `frontier_explorer.py`. This is the "minimum distance on the inset goal"
  half of B2 (`design-pass1-scorer.md`), brought forward.
- The rejected candidate is recorded with its reason, as the costmap
  rejections are (F45).

**Test**: a unit test that a frontier whose inset goal falls inside the
tolerance yields no goal at that point. Written with the fix.

**Done (2026-12-03):**

- **Cause:** `min_frontier_dist` is checked on the frontier cell; the goal
  is then pulled `goal_inset_m` (0.3 m) toward the robot, so it could be
  0.2 m away.
- **Fix:** a new filter, `keep_goal_outside_tolerance`, on the distance
  from the robot to the inset goal. New parameter `min_goal_dist_m`:
  0.0 (off) by default, **0.6 on the robot**. The candidate is dropped,
  not moved.
- **Recorded:** each decision record now has `dropped`, the number of
  cells each filter refused.
- `test_launch_units.py` pins the robot value above `xy_goal_tolerance`.

### TF46.11 Keep the planner out of gaps the controller refuses

- Run `wed03`, goals 11, 31, 32, 33: the plan ran 0.18–0.23 m from a wall
  (cost 80–96); the robot stopped 0.5 m short four times.
- **First:** ask the operator what is at about (-0.85, 0.1) on the `wed03`
  map. If it is a real opening about 0.4 m wide, the robot should never
  be routed through it.
- **Then choose one, from the Kilted source:** raise SmacPlanner2D's
  `cost_travel_multiplier` (default 1.0), or make cells above some cost
  below 99 impassable to the planner. Report the choice before changing a
  file.
- When no path remains, the goal must fail as *no valid path* so the
  explorer blacklists it, not time out.

**Test**: a robot run past the same gap; `test_nav2_params.py` pins the
value once settled.

**Done so far (2026-12-03):**

- **What is there:** the legs of a table, wires, and the operator's legs.
  Clutter, not a passage. Marked on the map in the results file.
- **Kilted source:** a step costs `1 + cost_travel_multiplier * cost / 252`
  (`node_2d.cpp`). The impassable threshold is hard-coded at cost 253
  (`GridCollisionChecker::inCollision`); no parameter sets it.
- **Choice:** `cost_travel_multiplier` 1.0 → **3.0** in
  `nav2_params_explore_real.yaml`. At cost 90 a step costs 2.07 times open
  floor, up from 1.36.
- **Only that file:** the `sim` and `real_mini` files use NavFn, which has
  no such parameter.
- **Not chosen:** a larger global `robot_radius`. It would bring back
  *"Start occupied"* whenever the robot stands near a wall.
- **Limit:** a preference, not a ban. A path always exists, so the *no
  valid path* bullet above is not met. If TF46.13 still routes the robot
  through a gap, the larger radius is next.
- `test_nav2_params.py` pins the plugin and a value above upstream's 1.0.
  The exact value is pinned once settled.

### TF46.12 Check the clearance floor; record it in telemetry

- Run `wed03`: goals 9 and 31 were 0.29 and 0.25 m from a mapped wall when
  chosen, under the 0.37 m floor.
- Find out whether the floor is measured another way, or whether 0.20 did
  not reach the node.
- Add `clearance_margin_m` and `robot_radius` to the `session_start`
  parameters.
- Not covered by any floor: goal 10's wall was mapped during the approach.

**Test**: a unit test on the floor with a wall 0.25 m from a candidate.

**Done (2026-12-03):**

- **0.20 did reach the node:** the `wed03` decision records carry
  `clearance_margin_m` 0.2 in their tuning.
- **Cause:** the floor was measured at the frontier cell, and the goal is
  0.3 m from it.
- **Fix:** `keep_clearance_floor` measures the clearance at the goal.
- `session_start` now records `clearance_margin_m`, `robot_radius` and
  `min_goal_dist_m`.
- Replay of `wed03` with both fixes: results file, *Replay of `wed03`*.

### TF46.13 Next robot run, with the full bag on the robot

- **Fresh map name.** A reused name resumes the old map and the planner
  finds no path (`diag5`, `band1`).
- Record on the robot with the topic list in `notes.md`, *Exploration
  control*. The VM's `wed03` bag lacked the costmaps, `/scan`, the velocity
  chain and `/collision_monitor_state`.
- Nav2 stays at `warn`: `dome2` does not pass `log_level` and the
  two-launch route hangs (I31).

**Test**: the run itself; results in the results file.

**Done (2026-12-03):** run `thu08`; results file, *Run `thu08`* and the
two sections after it.

### TF46.14 Say why no goal was found; end as done when only the floor refuses

- Run `thu08` ended `NO_TARGETS_BLOCKED` with 8 large clusters left. A
  replay showed every one refused by the 0.37 m clearance floor, apart
  from 3 cells whose goal the robot was already standing on.
- **The floor stays** (decided 2026-12-03), and none of the 8 is a door.
  So the run was complete, and the outcome name was wrong.

**Part A: record the refusals.** Each `no_frontier` telemetry row carries
`dropped`, the cells each filter refused, as a decision record does.

**Part B: the right outcome.** When the patience window runs out, the
session ends `EXPLORED_DONE` if every cell of every large cluster was
refused for a reason that will not change:

- its goal is under the clearance floor;
- its goal is nearer the robot than `min_frontier_dist` or
  `min_goal_dist_m` (the robot is already there).

It ends `NO_TARGETS_BLOCKED`, as now, if any cell was refused by the
blacklist, by the costmap (`rejected`), by `max_frontier_dist`, or
because no path reaches it.

- `session_end` records which of the two it was.
- `spec.md` changes with it: *Ending*, and the `outcome` line of the
  `ExploreArea` action.
- `dome_mission` reads the outcome; it needs no change, but check its
  handling of `EXPLORED_DONE` is what is wanted here.

**Test**: unit tests, written with the change:

- a map whose only large frontier is under the floor ends `EXPLORED_DONE`;
- the same map with that frontier blacklisted, or costmap-rejected, ends
  `NO_TARGETS_BLOCKED`;
- a `no_frontier` row has `dropped`;
- the `thu08` last snapshot, replayed, is classed as done.

**Done (2026-12-03):**

- **Part A:** each `no_frontier` row now has `dropped`.
- **Part B:** a blocked decision carries `is_settled`
  (`ScoredCells.is_settled`). When patience runs out on a settled tick the
  session ends `EXPLORED_DONE`, without the blacklist-clear retry.
- **The distance filter is split in two**, `keep_beyond_min_dist` and
  `keep_within_max_dist`, since only the first is settled. `dropped` uses
  the new names; `keep_within_dist_range` is gone.
- **Too-small clusters count as settled**, so a map with only small
  clusters left now ends done after the patience window. Before, it ended
  blocked.
- **With path distance on (F30, off today) a blocked tick is never
  settled:** cells no path reaches are not counted in `dropped`.
- `session_end` needs no new field: its `outcome` already says which.
- **Tests:** 10 added; the `thu08` last snapshot is a fixture and replays
  as settled. 488 pass (the 4 `test_map_validation` tests need a live
  stack and were left out).
- **`dome_mission` is unaffected:** `mission_fsm.py` `on_done` returns to
  idle on either outcome.
