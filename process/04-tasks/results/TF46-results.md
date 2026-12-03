# TF46 results

Run results and measurements for `TF46-finish-a-run.md`, by step.

## TF46.0 — Confirm how footprint clearing behaves

**Result 2026-12-02: it does not behave as F46 assumed. Stopped before
TF46.1.**

### From the source (Nav2 `kilted` branch, `static_layer.cpp`)

- `footprint_clearing_enabled` defaults to `false`;
  `restore_cleared_footprint` defaults to `true`.
- The cells under the footprint polygon are set free in the layer's grid,
  copied to the master grid, then restored in the layer.
- **In a costmap that is not rolling, the footprint's position is
  recomputed only when new map data has arrived** (`updateBounds` returns
  before `updateFootprint` otherwise). The global costmap is not rolling.

### Measured (standalone `nav2_costmap_2d`, installed 1.4.2, isolated domain)

A map with one lethal cell; the robot is moved to 0.09 m from it, as in
`f45run1`. Same parameters as the robot's global costmap.

| Moment | Clearing off | Clearing on |
|---|---|---|
| Robot moved next to the obstacle, no new `/map` (8 s watched) | 99 | **99** |
| After a new `/map` | 99 | **0** |
| Robot moved away, no new `/map` (3 s watched) | 99 | 0, and the obstacle cell is still 0 |

### What it means

- **The option works, but only on a map update.** Between updates the
  cleared patch stays where the robot was at the last one.
- `slam_toolbox` publishes `/map` every `map_update_interval` seconds (see
  `mapper_params_online_async.yaml`). The explorer retries a start-occupied
  goal within about a second and gives up after three, so **in `f45run1`
  the setting alone would probably not have saved the run.**
- **Side effect:** the obstacle stays cleared where the robot was until the
  next map. The robot was standing there, so this is low risk.
- Harness: session scratch, not kept; a Python node publishing `/map` and
  the `map`→`base_link` transform, reading the costmap topic.

### Decision

The owner chose **option 1** (2026-12-02): keep footprint clearing and make
the explorer wait for a fresh map after a start-occupied abort (TF46.1a).

### Two figures behind the wait's constants (bag `f45run1`)

- `/map` arrived every 10.0 s (median and maximum of 22 messages),
  **including while the robot stood still** (two maps during the 22 s
  stall). So a wait of up to 15 s will normally see one.
- `/global_costmap/costmap` was published every 2.0 s (median), slower than
  its configured 1 Hz. Hence a 3 s settle after the map arrives.

## TF46.2 — Record what the stall needs

**Result 2026-12-02:**

- Bag recipe in `notes.md` extended with `/cmd_vel_nav`,
  `/collision_monitor_state` and `/global_costmap/costmap`.
- **A debug log level cannot be passed today.** `dome_nav`'s Nav2 unit
  takes a `log_level` (`launch_units.py`, default `warn`), but the dome2
  launch does not set it, and it would apply to every Nav2 server at once.
  Changing that is a dome2 change and was not made. TF46.6 works from the
  bag.

## TF46.3 — Tests

**Result 2026-12-02:** `python3 -m pytest test/ -m "not manual"`: 470
passed (458 before F46, 12 new). Ruff clean on the changed files.

## TF46.5 — Two robot runs: the stage R gate

**First run 2026-12-02 (robot, `f46run1`): the gate is not passed.** 181 s,
6 goals: 1 reached, 4 stuck, 1 timeout; ended `NO_TARGETS_BLOCKED`
(`wedged`). Bag `~/bags/f46run1`, load mean 2.2, peak 3.0.

### F46's own fix was not exercised

- *"Start occupied"*: **0** in the log. No `start_occupied_wait` event.
- So nothing here says whether footprint clearing plus the wait works.

### How it ended: the collision monitor held the robot still

- Goals 4, 5 and 6 each ended `stuck` with the robot not moving, at
  (-0.67, 1.33). **The owner saw the robot hit a doorjamb, then stand just
  clear of it.**
- From the bag, 13:10:00 to 13:11:04:

  | Stage | Command |
  |---|---|
  | Controller (`/cmd_vel_nav`) | 0.06–0.14 m/s forward, turning 0.2 rad/s |
  | Smoother (`/cmd_vel_smoothed`) | the same |
  | Collision monitor (`/cmd_vel`) | **nothing published** |

- `/collision_monitor_state` reported `FootprintApproach`, action 3
  (approach), from the start of each of the three goals to its end.
- **This is the case F29's notes predicted:** with scan points inside the
  footprint polygon (0.17 m radius, against a true 0.16 m), the monitor
  scales every command to zero, forward, reverse and turning alike. Once
  the robot is within about a centimetre of something, nothing the
  navigation stack sends can move it.
- The map puts the nearest obstacle 0.13 m from the robot's centre there;
  the robot's cell costs 96 in the global costmap, just under the 99 that
  would have meant *"Start occupied"*.

### Goal 1: the controller commanded almost nothing

- Goal 1 ended `stuck` after 33.9 s with the robot still at its start.
- Here the **controller's own output** was 0.01–0.02 m/s from 13:08:18;
  the monitor was not involved (state unchanged, `/cmd_vel` equal to the
  smoothed command).
- The robot's own cell cost 78 in the local costmap, with the nearest
  lethal cell 0.22–0.28 m away. Nav2 logged *"Failed to make progress"* and
  a control loop at 7.4 Hz against 20 Hz.
- Same signature as goal 3 of `f45run1`, except that there the robot's
  cell was free. **Cause still not established.**

### Three ways the robot stops, now told apart

| | Who zeroes the command | Seen in |
|---|---|---|
| Planner refuses the start | no plan at all (*"Start occupied"*) | `f45run1` goals 7–9 |
| Controller asks for nothing | controller | `f45run1` goal 3, `f46run1` goal 1 |
| Collision monitor blocks everything | collision monitor | `f46run1` goals 4–6 |

### Also seen

- `no_frontier` rows written before the map or the pose is available
  (`reason` `no_map`, `no_tf`) have no `rejected` field. The spec says
  every such row has one. Small; not fixed here.
- The map was saved at the session end (13:11:05).

### Run `diag2` (2026-12-02, 16:17–16:25): gate not passed

Bag `~/bags/diag2` (72 MB), Nav2 at `info`, started as a second launch
(`bl dome_nav robot.launch.py --unit nav2 --log_level info`) beside
`dome2 --options "d sl e vo pad"`. Two sessions:

- **Session 1** (16:17:20): 8 goals, 3 reached, ended `NO_TARGETS_BLOCKED`
  (`wedged`, three stuck goals in a row).
- **Session 2** (16:22:26): 11 goals, 8 reached, stopped by the operator
  with the robot against a wall.
- **No *"Start occupied"*** in either, so F46's fix was again not exercised.

**The inflation band is almost empty.** Robot radius 0.17 m; inflation
radius 0.20 m global, 0.25 m local. The planner sees added cost only in
the 3 cm beyond the inscribed ring, so plans skim walls.

- The robot's centre was inside the local inflation band for 20% of the
  run (17% in the global costmap).
- Closest approach of the centre to a mapped lethal cell: 0.15 m.
- The operator saw the same: *"the robot seems to easily go inside the
  inflation areas"* (`scratchpad/screenshot-336.png`).

**Three stalls, three signatures:**

| When | Robot at | What the bag and the Nav2 log show |
|---|---|---|
| Goal 3, 16:19 | (1.11, 0.48), 0.46 m from a wall | Path crossed cells that are inscribed (99) in the local costmap and 96 in the global one. Controller output about 0.01 m/s. Scan and TF stale for 5 s (monitor state *invalid source*). |
| Goals 6–8, and goal 1 of session 2, 16:20–16:22 | (1.25, 5.14), 0.34 m from a wall | Path needed a 60° turn and began in local cost 78. Controller output about 0.01 m/s for 90 s; nothing logged but replans at 1 Hz. The next goal, from the same pose and along the same path, drove off after 9 s. |
| Goals 10–11, 16:24 | (2.52, 3.81), at the wall | The robot followed its path to 0.21 m from the mapped wall (cost 96 in both costmaps, scan minimum 0.14 m). Then *"no valid path found"* 17 times, backup *"Collision Ahead"* twice, and `FootprintApproach` on the spin. |

**The controller is the source of the open-floor stalls.** `/cmd_vel_nav`,
`/cmd_vel_smoothed` and `/cmd_vel` agree throughout, all near zero, and the
collision monitor reported no action during goals 6–8.

**Reading, not tested:** with a 0.25 m radius and scaling 3.0 the local
band is a cliff (zero cost outside, 78 or more of 100 inside). The global
path runs inside it, and MPPI scores standing still as cheaper than
entering. That the same path was later driven fits a sampled optimiser
leaving a local minimum by chance.

**Not determined:**

- Why the planner found no path from a start cell of cost 96 at the wall.
- Why the first attempt at the second launch (run name `diag1`) left an
  empty Nav2 container with nothing logged. The same command worked on the
  next try, so `--log_level info` is not the cause.

**Proposed:** TF46.7, widen the inflation so cost falls off gradually.

### Run `diag4` (16:42–16:46): wider inflation did not help

Inflation 0.5 m, scaling 4.0 on both costmaps (TF46.7). Bag
`~/bags/diag4`. 9 goals, 2 reached, ended `NO_TARGETS_BLOCKED`.

- **Two controller stalls on open floor**, at (0.44, -4.36) and
  (2.54, -2.49): output about 0.01–0.02 m/s, robot's own cell free in the
  local costmap, 0.5–0.6 m from the nearest lethal cell.
- **One wall stall**, at (2.63, -1.38): the robot followed its path at
  0.18–0.25 m/s to 0.21 m from a mapped wall (cost 89 in both costmaps),
  then `FootprintApproach` blocked every command for 65 s.
- **The two costmaps mostly agree.** Of the cells blocked in the local
  costmap, 3–18% were passable in the global one, all at obstacle edges.
- The operator's reading: *"the inflation seems too big and it still drives
  into it and gets stuck"*.

Run `diag5` (17:09) is void: the planner found no path from the start, so
the controller never ran. The launch had resumed a saved map; the global
costmap showed the robot enclosed while the local one showed open floor.

### Why inflation alone does not keep the robot off walls (source, `kilted`)

- **Only the inscribed ring is a hard limit**, for planner and controller
  alike. The band beyond it is a preference.
- **Planner:** SmacPlanner2D prices a step at
  `1 + cost_travel_multiplier * cost/252` (`node_2d.cpp`). The multiplier
  is at its default, 1.0, so the costliest passable cell costs twice a
  free one.
- **Controller:** `CostCritic` adds the cell cost times 3.81/254; its
  `critical_cost` starts at `near_collision_cost` 253, the ring itself.
- **So there is no buffer** between allowed and wedged.

### The critic thresholds (source, `kilted`)

The goal is the last pose of the global plan.

| Critic | Active | Scores |
|---|---|---|
| `PathFollowCritic` | beyond its threshold | distance from the trajectory's end to a point further along the path |
| `GoalCritic` | within its threshold | mean distance to the goal |
| `GoalAngleCritic` | within | yaw error at the goal |
| `PathAlignCritic` | beyond, and only if a trajectory reaches path point `offset_from_furthest` (20) | distance off the path |
| `PathAngleCritic` | beyond, and only above `max_angle_to_furthest` | yaw error to the path |
| `PreferForwardCritic` | beyond | reverse motion |
| `CostCritic`, `ConstraintCritic` | always | cost under the trajectory; speed limits |

- **`nav2_params_explore_real.yaml` had `GoalCritic` at 0.5 and
  `PathFollowCritic` at 1.4**, so from 0.5 to 1.4 m from the goal neither
  ran. The sim file and `nav2_params_real.yaml` have both at 0.5; the mini
  and localization files both at 1.4.
- The optimiser has no progress term of its own (`optimizer.cpp`).
- Five of the seven controller stalls in `diag2` and `diag4` had the robot
  0.69–1.16 m from its goal. `diag2` goals 7 and 8 (about 2.5 m) did not.

### Experiment `band1`: straight legs on open floor, both thresholds

`scratchpad/critic_band_test.py` (first version), launch `d sl n pad`,
threshold set on the running controller. Rows:
`~/critic_band_test_open1.jsonl`. Legs that began 0.5–1.1 m from the goal:

| | 1.4 | 0.5 |
|---|---|---|
| Out: first moved after | 0.6–0.8 s | 0.4 s |
| Out: top speed | 0.11–0.13 m/s | 0.14–0.21 m/s |
| Out: average speed | 0.06–0.08 m/s | 0.07–0.13 m/s |
| Back (with a half turn): time | 9.6–20.4 s | 1.0–11.3 s |
| Back: average speed | 0.01–0.04 m/s | 0.06–0.09 m/s |
| Legs | 4 out, 4 back | 6 out, 3 back |

- **The prediction that a stopped robot stays stopped was wrong.** It
  moved within 1.7 s on every leg at either setting.
- **At 1.4 it crawls in the band**; at 0.5 it is quicker.
- **Weak as a pair:** start spot and heading differed between passes, few
  legs, and the 0.5 m goal tolerance ended several legs after 0.2–0.4 m.
- Both 1.8 m legs at 0.5 aborted on *"no valid path found"*: the point
  ahead was not plannable. Not counted.

**Decision 2026-12-02:** keep `PathFollowCritic.threshold_to_consider` at
0.5 in the real explore file. **Not shown to cure I21.**

### Experiment `band2`: the same legs beside a wall

Revised script (legs of 1.0, 1.2, 1.4 m along a fixed line, planner
pre-check), fresh map `band2`, robot's centre 0.38 m from a wall by lidar,
inflation 0.5 m. Rows: `~/critic_band_test_wall1.jsonl`. Twelve legs per
setting, 25 s limit each.

| | 1.4 | 0.5 |
|---|---|---|
| Legs not reached | **7 of 12** (all timeouts) | 2 of 12 (1 timeout, 1 planner abort) |
| Out: median average speed | 0.030 m/s | 0.091 m/s |
| Out: median time | 20.4 s | 7.5 s |
| Back: median average speed | 0.028 m/s | 0.069 m/s |
| Back: median time | 25.0 s (limit) | 6.2 s |

- **The exploration stall reproduces at 1.4 beside a wall.** Worst leg:
  1.0 m ahead, 30° off the heading, 0.19 m covered in 25 s.
- **At 0.5 no leg crawled.** Its one timeout covered 0.81 m with a top
  speed of 0.41 m/s; its one abort was the planner (*"no valid path
  found"*, 14 times), not the controller.
- **So the stall needs both:** the threshold gap and cost on the path. On
  open floor the gap gives a crawl (`band1`); beside a wall it gives a
  stall.
- **Caveat:** at 1.4 a leg that timed out left the robot facing the wrong
  way for the next one, so three of its six out legs began 120–150° off
  the heading. Among out legs that began within 50° of it: 1 of 3 stalled
  at 1.4, 0 of 5 at 0.5. Same direction, small numbers.

**Conclusion:** the threshold gap is a cause of I21's controller stalls,
and 0.5 removes it in this test. Not yet confirmed in an explore run.

### Experiment `band3`: wall legs after putting six values back to upstream

Reverse speed, `PathAngleCritic` and `PathFollowCritic` offsets,
`PathAlignCritic` weight, local costmap 3 m, smoother acceleration
(`process/02-doc/nav2-params-vs-upstream.md`). Threshold 0.5, same wall
set-up, 12 legs. Rows: `~/critic_band_test_wall2.jsonl`, label
`wall-upstream`.

| | 0.5 before (`band2`) | 0.5 with upstream values |
|---|---|---|
| Legs not reached | 2 of 12 | **0 of 12** |
| Leg time, shortest to longest | 2.3–25.0 s | 6.9–12.6 s |
| Out: median distance covered | 0.53 m | 0.92 m |
| Top speed, median | 0.21–0.25 m/s | 0.28–0.29 m/s |
| Out: median average speed | 0.091 m/s | 0.088 m/s |
| Back: median average speed | 0.069 m/s | 0.089 m/s |

- **Every leg arrived, in much the same time.**
- **It drives further into each goal** (about 0.9 m of a 1.0–1.4 m leg,
  against about 0.5 m), so the legs take longer though it moves faster.
- On out legs that began 36–46° off the line it took 1.8–5.4 s to start
  moving forward: it turns first.
- One pass, not repeated.

### Run `diag6` (18:11–18:15): ended on its own, 7 of 9 reached

Threshold 0.5 and the six upstream values in; inflation still 0.5 m; a
fresh map (the room had a new wall). Bag `~/bags/diag6`. Ended
`NO_TARGETS_BLOCKED` after 4 min 9 s **without operator help**; the map
was judged *"pretty complete"* by the operator.

- **No open-floor controller stall.** Goals 1–6 were reached in 7.5–18.5 s
  each; goal 8 after a 5.9 m drive.
- **Why it ended is recorded:** every remaining frontier candidate was
  rejected for a goal cell of cost 99 or 100 (five listed, ten large
  clusters).
- **Goal 7 (timeout, 55 s):** the robot crawled for 40 s at (2.2, 4.2),
  0.79 m short. The path ahead crossed cells inscribed in the local
  costmap (99) and 96 in the global one.
- **Goal 9 (stuck):** it drove to 0.21 m from a wall, 0.19 m short of the
  goal, and `FootprintApproach` blocked every command for 20 s. The robot
  was left there when the session ended.

**Both failed goals were placed next to a wall.** Distance from the goal
to the nearest mapped wall:

| Goals | Outcome | Goal to wall |
|---|---|---|
| 1–6, 8 | reached | 0.37–1.55 m |
| 7 | timeout | 0.21 m |
| 9 | stuck | 0.19 m |

The explorer's floor is `robot_radius` + `clearance_margin_m` = 0.22 m
(`frontier_explorer.py`, `launch_units.py`), 5 cm outside the forbidden
ring and inside the distance at which the collision monitor holds the
robot. Nine goals, but a clean split.

**Gate:** not claimed. The run ended itself and explained why, but its
last goal ended in a collision-monitor hold.

Operator's notes: the robot stops rather abruptly about 0.5 m from a goal
(the 0.5 m goal tolerance, with the smoother's deceleration now 2.5 m/s²);
walls in the map are all present but not quite straight.

### Run `wed03` (19:39–19:45): 8 goals driven and reached, 5 failed, 20 instant

First explore run with `clearance_margin_m` 0.20. Fresh map. 33 goals,
ended `NO_TARGETS_BLOCKED` after 6 min 18 s.

**Evidence:** telemetry, decisions and snapshots files on the robot; bag
`~/bags/wed03` (21.6 MiB), recorded on the VM with `/odom`, `/plan`, `/tf`,
`/explore/status` and the `navigate_to_pose` feedback and status only. **No
costmaps, `/scan`, velocity chain or `/collision_monitor_state`**, so it
cannot show which stage zeroed a command.

**Goals 11, 31, 32, 33: one narrow gap, four times**

- All four plans leave about (-1.0, -0.77) heading north. From 0.5 to
  1.1 m along, the path is 0.18–0.23 m from a mapped wall (global cost
  80–96). Robot radius 0.17 m: 1–6 cm a side.
- The robot stopped about 0.5 m short of that stretch each time. Goals 32
  and 33: 3 cm moved in 20 s, a 1.7–1.9 m plan republished every second,
  no recoveries counted.
- The robot's own cell had cost 0, 0.5 m from the nearest wall. **Not
  start-in-inflation.**
- Fits *Why inflation alone does not keep the robot off walls* above: the
  planner accepts anything under cost 99.
- Not known: what is physically at about (-0.85, 0.1).

**Goals 5–8, 13–20, 22–30: reached in 0.0–0.1 s without moving**

- Each goal was 0.22–0.43 m from the robot, inside the 0.5 m
  `xy_goal_tolerance`. The explorer then chose the same frontier again.
- A burst ended only when the frontier changed.

**Goal 10 (stuck):** 0.36 m from a wall when chosen, 0.19 m when it
failed; the wall was mapped in during the approach. 0.13 m driven.

**The 0.37 m floor:** goals 9 and 31 were 0.29 m and 0.25 m from a wall
when chosen (decision-file map, cells of 65 or more). Whether the floor is
measured differently or is not applied is **not checked**; the telemetry
does not record `clearance_margin_m`.

**The `band1` launch before it (19:20)** failed every plan with *"no valid
path found"*: it had resumed the map saved at 17:14, as run `diag5` did.
Fresh map names (`wed00`–`wed03`) planned normally.

### Replay of `wed03` with TF46.10 and TF46.12 (2026-12-03)

The 33 `wed03` decision records, picked again by the new code with
`min_goal_dist_m` 0.6. Each record is replayed from its own map and robot
position, so this shows the pick, not how the run would have gone on.

**The floor question is answered.** The records carry `clearance_margin_m`
0.2: the value reached the node. The floor was measured at the frontier
cell; the goal is 0.3 m from it.

| | Recorded | Replayed |
|---|---|---|
| Goals under 0.5 m from the robot | 21 | 0 |
| Nearest goal to the robot | 0.22 m | 0.63 m |
| Goals under 0.37 m from a wall | 13 | 0 |
| Least wall clearance at a goal | 0.26 m | 0.38 m |

- Wall clearance here is the explorer's own measure (map cells of 65 or
  more), so goals 9 and 31 read 0.33 and 0.26 m, not 0.29 and 0.25 m.
- Nine of the 13 goals under the floor are goals 22–30, one frontier
  chosen nine times.
- 21 goals were inside the tolerance; the run summary above counts 20
  reached without moving. The difference is not looked into.
- **Still short hops:** goals 22–30 replay to a goal 0.63–0.64 m away. The
  robot would drive about 0.14 m and be inside the tolerance. Whether that
  loops is for the robot run (TF46.13) to show.
- Every record still yields a goal; none becomes blocked.

### Run `thu5` (2026-12-03, 15:03–15:06): short, no bag

First robot run with `min_goal_dist_m` 0.6. Stopped by shutdown after
three minutes, so it is not the TF46.13 run.

- 8 goals sent, 5 reached, 1 stuck (goal 4), 1 timeout (goal 7), 1 cut off.
- Nearest goal 0.68 m from the robot. No goal reached without moving.

### Run `thu08` (2026-12-03, 17:26–17:32): TF46.13, 15 of 17 reached

Fresh map, all on the robot, `--options "d sl n e vo"`. Bag
`~/bags/thu08` (564 s, 65 MB). Session ended on its own:
`NO_TARGETS_BLOCKED`.

| | `wed03` | `thu08` |
|---|---|---|
| Goals sent | 33 | 17 |
| Reached | 28 (20 without moving) | 15 |
| Failed | 5 | 2 (both stuck) |
| Goals under 0.5 m from the robot | 21 | 0 |
| Same frontier chosen again | 9 times | never |

**TF46.10 holds.** The nearest goals were 0.62 m (goal 7) and 0.66 m
(goal 9). The robot moved 0.10 and 0.14 m and was inside the tolerance:
the short hop the replay predicted. Neither repeated.

**The two failures:**

- Goal 12, 5.4 m away at (2.29, 1.33): stuck after 40 s, moved 0.28 m.
- Goal 13, 5.5 m away at (6.75, -1.25): stuck after 63 s, moved 4.69 m.
- Not looked into yet; the bag has the costmaps and the velocity chain.

**The end is I20 again.** 28 `no_frontier` ticks, reason `filtered`:
70 raw clusters, 8 of them large, none yielding a goal, `rejected` empty.
The blacklist was cleared once (2 entries) and nothing changed.

- **Which filter refused them is not recorded:** `dropped` is written
  only on a decision record, and a `no_frontier` tick writes none.
- `keep_clearance_floor` is the likely one. It dropped the most cells in
  every decision of the run (142–918 per decision).

**Bag contents:** `/scan`, both costmaps, `/plan`, the three velocity
topics, `/collision_monitor_state` (6 messages), `/tf`, `/odom`, `/map`.
**`/navigate_to_pose/_action/status` has no messages.**

**Coverage (seen by the user):** about 90% of the space mapped, walls
mostly correct.

**Not checked:** TF46.11
(`cost_travel_multiplier` 3.0) against the plans in the bag; TF46.12's
wall clearance at each goal.

### Replay of the `thu08` end: the clearance floor blocked it

The four `no_target` snapshots, picked again with the run's own tuning
and with one value changed. Last tick (194 cells in the 8 large clusters):

| Tuning | Clearance floor | Too near (`min_frontier_dist`) | Inside tolerance | Goal |
|---|---|---|---|---|
| As run (margin 0.20, floor 0.37 m) | 143 | 27 | 24 | none |
| `clearance_margin_m` 0.05 (floor 0.22 m) | 123 | 27 | 24 | (2.87, -3.31) |
| `min_goal_dist_m` 0 | 167 | 27 | — | none |

- **The floor ended the run.** 20 cells pass a 0.22 m floor and none pass
  0.37 m. Turning TF46.10's filter off frees no goal.
- All four snapshots agree; the blacklist (13 cells while set) is not the
  cause.
- **This is I20's mechanism for this run:** refused by the explorer's own
  filter, so `rejected` (costmap refusals) stays empty.
- Whether the goal at (2.87, -3.31) is one the robot could reach is not
  checked.

**Decision (2026-12-03): the 0.37 m floor stays.** The aim is to map walls
and space, and that does not need a goal nearer a wall than this. No
fallback to a lower floor. Frontiers the floor refuses are left unvisited.

### The 8 clusters left at the end of `thu08`

All on the outer edge of the mapped space. Clearance is the best wall
distance any goal in the cluster would have (floor 0.37 m).

| # | Centre (x, y) | Length | Best goal clearance |
|---|---|---|---|
| 1 | (3.35, -3.23) | 1.90 m | 0.29 m |
| 2 | (0.98, -4.76) | 1.70 m | 0.37 m |
| 3 | (0.09, -4.08) | 1.65 m | 0.31 m |
| 4 | (0.99, 0.48) | 1.20 m | 0.22 m |
| 5 | (5.59, 4.75) | 1.15 m | 0.07 m |
| 6 | (1.97, -4.63) | 0.85 m | 0.19 m |
| 7 | (2.09, 1.29) | 0.65 m | 0.30 m |
| 8 | (-0.49, -2.94) | 0.60 m | 0.17 m |

- **None is a door** (the user, of 1, 4 and 7, the three that looked like
  openings on the map). The run was complete.
- Cluster 2 has 3 cells whose goal passes the floor; the robot was 0.39 m
  from the cluster, so those goals were inside the tolerance.
- So `NO_TARGETS_BLOCKED` was the wrong outcome for this run: TF46.14.
