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

### Bag `thu08`: why goals 12 and 13 stuck

**Both goals were sent to a cell that was unknown in the SLAM map, behind
a wall as seen from the robot.** The explorer measures distance, and pulls
the goal 0.3 m back, along the straight line to the robot. For a frontier
5 m away on the far side of a wall, that line crosses the wall and the
goal lands in an unmapped pocket.

| | Goal 12 | Goal 13 |
|---|---|---|
| Frontier cell | (2.05, 1.15), 5.7 m away | (6.75, -1.55), 5.8 m away |
| Goal when sent | unknown cell | unknown cell |
| Wall cells in the first 1.5 m of the line to the robot | 6 | 2 |
| Route through known space | none | yes |
| Plan | 7.8 m, 6.6 m of it through unknown, leaving the room at cost 96 | last 1.3 m at cost 62–96 |
| Controller | near zero for 40 s | zero for the last 18 s, 1.29 m of plan left |

- Costs are the global costmap's, 0–100; 99 is the inscribed radius.
- **The whole velocity chain agrees** in both stalls: the controller
  (`/cmd_vel_nav`) asked for zero, and the smoother and the collision
  monitor passed it on. The collision monitor did not act.
- **The clearance floor could not help.** It measures distance to mapped
  walls; around an unmapped goal there are none yet. Goal 13's pocket was
  mapped only as the robot drove up.
- **A goal in an unknown cell is not in itself the fault:** 10 of the 17
  goals were, and 8 of them were reached. Lidar rays leave unknown stripes
  across open floor. The two that failed had a wall on the line.

**Replay with path distance on (F30, flag off in the run).** All 17
decisions, picked again:

- Every replayed goal is in a known free cell.
- **Decisions 12 and 13 both pick (2.40, -3.40)**, which the run sent next
  as goal 14 and reached.
- 6 of the other 15 picks move more than 0.5 m; decision 16 yields no goal.
- A replay shows the pick, not how the run would have gone on.

**TF46.11 (`cost_travel_multiplier` 3.0).** Worst global cost crossed by
any plan, per goal: 0–72 for 12 goals, 86 for goal 1, 99 for goal 2
(reached), 96 for goals 12 and 13. The multiplier did not keep the planner
out of a cost-96 squeeze when the goal lay beyond it.

**TF46.8.** No stall on open floor in this run. Both stalls had a
high-cost path ahead.

Scripts: `bag_goals.py`, `bag_pose.py`, `bag_plan.py`, `bag_route.py`,
`bag_plan_costs.py`, in the session scratchpad; not kept in the repo.

### Run `thu10` (2026-12-03, 19:38–19:41): flag not on; wedged at a wall

Fresh map, all on the robot, `--options "d sl n e vo"`. Bag
`~/bags/thu10` (30 MB). Meant as TF46.5's second run with path distance
on. **It does not count: the flag was off.**

**Why the flag was off.** It was set with `ros2 param set` before the
`ExploreArea` goal, as TF46.15 planned. The explorer reads every
parameter once at startup (`explore_context.py`, the note on
`tuning_field`), so the new value was never used.

- `session_start` and all 9 decision records carry
  `use_path_distance: false`.
- `ros2 param get` returns the new value all the same, so it is no check.

**The run.** 9 goals, 6 reached, 3 stuck. Ended `NO_TARGETS_BLOCKED` by
the wedge rule (`wedged`, three stuck goals in a row) after 3 minutes.

| Goal | Result | Detail |
|---|---|---|
| 1–6 | reached | 1.4 to 3.9 m each |
| 7 | stuck after 30 s | drove 1.08 m, stopped 0.18 m short |
| 8 | stuck after 21 s | moved 0.00 m |
| 9 | stuck after 21 s | moved 0.00 m |

**Goal 7 put the robot against a wall** (the owner saw it end very close
to a wall, not touching).

| | When chosen | When it ended |
|---|---|---|
| Goal to nearest wall cell centre | 0.33 m | 0.11 m |
| Goal's cell | free | free, global cost 99 |
| Robot to nearest wall cell centre | — | 0.20 m, global cost 80 |

- The wall was only partly mapped when the goal was chosen and filled in
  as the robot drove up.
- **Not checked:** whether 0.33 m should have passed the 0.37 m clearance
  floor. It depends on how the floor measures the distance.

**The collision monitor held the robot, not the controller.** From the
bag:

| Time | Controller (`/cmd_vel_nav`) | Collision monitor (`/cmd_vel`) | Robot (`/odom`) |
|---|---|---|---|
| 19:39:47–56, goal 7 | 0.15–0.25 m/s forward, turning right | the same | moving |
| 19:39:59 to the end of goal 7 | back at 0.07 m/s, turn 0.10 rad/s | nothing published | still |
| Goal 8 | back at 0.02 m/s, turn 0.09 rad/s | nothing published | still |
| Goal 9 | the same | nothing published | still |

- `/collision_monitor_state` reported `FootprintApproach`, action 3,
  from 19:39:57 to the end of goal 7, and again from about a second into
  goals 8 and 9 to their ends.
- **The controller asked to back away and turn through all three
  stalls.** The smoother passed that on; the monitor refused it.
- The planner had valid plans for goals 8 and 9 (8.3 m and 6.8 m).
- **This is the first F46 run's ending again** (*How it ended: the
  collision monitor held the robot still*, above) and the start-wedge
  F29 was written for. It is not the stall of `thu08`'s goals 12 and 13,
  where the controller itself asked for zero.

**Also seen:** goal 8 was in an unknown cell, with the flag off. Whether
a path through known space led to it was not checked.

**What the run does not show:** anything about TF46.14, TF46.15 or
TF30.11. The ending was the wedge, not a settled refusal.

### The clearance floor measures about 0.05 m long (replay, 2026-12-03)

**How the floor measures** (`frontier_explorer.py`, `clearance_field` and
`keep_clearance_floor`): steps across the grid from the goal's cell to
the nearest wall cell, 1 for a straight step and √2 for a diagonal, times
the cell size. The goal is kept at 0.37 m or more.

**Goal 7 of `thu10`,** nearest wall cell 7 cells up and 1 across:

| Measure | Distance |
|---|---|
| The floor's count, 7.41 cells | 0.371 m (passes) |
| Straight line, cell centre to cell centre | 0.354 m |
| Straight line, cell centre to the wall cell's face | 0.329 m |
| Straight line, the goal point to the wall cell's face | 0.303 m |

- Step counting overstates a straight line by up to about 8%.
- The wall's face is half a cell nearer than its centre.
- The goal point is not at its cell's centre.

**Replay with an exact field** (straight-line distance to the wall cell's
face; the goal still measured at its cell). Not in the repo's code.

| | `thu08` | `thu10` |
|---|---|---|
| Decisions | 17 | 9 |
| Recorded goals the exact floor refuses | 4 (11, 12, 13, 17) | 3 (7, 8, 9) |
| Of those, goals that had been reached | 2 (11, 17) | 0 |
| Picks more than 0.5 m from the recorded goal | 3 (4, 12, 13) | 2 (8, 9) |
| Decisions left with no goal | 0 | 0 |

- **It does not move `thu10`'s goal 7.** The pick shifts one cell, 0.05 m,
  to a cell at 0.375 m. The robot would have driven to the same wall.
- **`thu08`'s goals 12 and 13** both become (2.35, -3.39), the goal the
  path-distance replay also picks.
- Goals 11 and 17 of `thu08` shift 0.07 and 0.10 m; goal 4 shifts 1.0 m
  through the clearance bonus, not the floor.
- **Not replayed:** the `no_frontier` ticks at the end of `thu08`, where
  the floor already refused all 8 clusters left.
- A replay shows the pick, not how the run would have gone on.

**Reading:** the exact measure is more honest and costs little, and it
is not the cure for the wedge.

**Made later the same day (TF46.17).** Replay through the changed code
gives the same counts: 6 of 17 picks change in `thu08`, 4 of 9 in
`thu10` (a pick counts as changed when it moves more than 0.05 m).
With path distance on as well, 14 of 17 and 9 of 9 change, and 4 and 2
of the recorded goals have no path. The field takes 0.08 s on a map of
`thu10`'s size on the robot.

### Why the monitor refused the way out in `thu10` (bag and source)

**Measured from `/scan`,** points moved into `base_footprint`, counted
inside the monitor's 0.17 m footprint circle:

| Time | Points inside 0.17 m | Nearest point |
|---|---|---|
| 19:39:55 | 0 | 0.28 m |
| 19:39:56 | 0 | 0.18 m |
| 19:39:57 | 0 to 41 within the second | 0.158 m |
| 19:39:58 to the end of the run | 36 to 42 | 0.157–0.158 m |

- `min_points` is 6; about 39 points were inside from then on.
- The points lie at a bearing of about 82°: **the wall was at the
  robot's left side,** not ahead of it.
- The true robot radius is 0.16 m, so the wall was at the body, within
  the lidar's noise.

**Source (Nav2 `kilted`, `polygon.cpp` and
`collision_monitor_node.cpp`, read 2026-12-03):**

- `Polygon::getCollisionTime` first checks the points inside the polygon
  at the current pose. With `min_points` or more it returns 0.0. **That
  check does not look at the velocity.**
- `processApproach` multiplies the command by
  `collision_time / time_before_collision`, so 0.0 gives a zero command.
- Neither file lets a command through because it moves away from the
  points, and there is no minimum velocity.
- Not read: `kinematics.hpp`, where the multiplication is defined. The
  bag agrees with zero on every component: no `/cmd_vel` at all.

**So the lock is by design, and the approach action leads into it.** It
slows the robot in proportion to the time left before the footprint
reaches the points, which brings the robot to rest with the points at
the footprint's edge. From there the static check holds every command.

- This confirms on `kilted`, with a count, what F29's source read
  (`jazzy`) predicted.
- **Ways out, none tried:** a footprint for the monitor smaller than the
  costmap's; turning `FootprintApproach` off for a short escape
  (`enabled` is settable while running, `notes.md`); a `stop` polygon
  ahead of the robot in place of `approach` on the whole footprint; F29's
  BackUp, which needs one of the others to get past the static check.

Scripts: `snap_end.py`, `chain.py`, `draw_goal.py`,
`strict_floor_replay.py`, `foot_pts.py`, in the session scratchpad; not
kept in the repo.

### Run `thu11` (2026-12-03, 20:14–20:18): 11 of 14 reached, ended `EXPLORED_DONE`

Fresh map, all on the robot, `--options "d sl n e vo"`. Bag
`~/bags/thu11`. First run with TF46.14, TF46.16 (monitor circle 0.14 m),
TF46.17 (exact floor) and TF46.18 (planner values). Path distance off.

| | `thu08` | `thu10` | `thu11` |
|---|---|---|---|
| Goals sent | 17 | 9 | 14 |
| Reached | 15 | 6 | 11 |
| Stuck | 2 | 3 | 0 |
| Aborted | 0 | 0 | 3 |
| Outcome | `NO_TARGETS_BLOCKED` | `NO_TARGETS_BLOCKED` (wedged) | `EXPLORED_DONE` |

**No freeze.** `/collision_monitor_state` has no message in the whole
bag: the monitor never acted. `/cmd_vel` followed the controller
throughout.

**Distance kept from things** (`/scan`, nearest point to the robot's
centre, per second, 240 s):

- Under 0.30 m in 11 seconds, under 0.25 m in 5, under 0.20 m in 1.
- Closest: 0.163 m for one second at 20:17:22, behind and to the right,
  15 points inside 0.17 m, gone the next second. The robot was backing
  at 0.08 m/s at the time. What it was is not known.

**The three aborts were one episode,** goals 7, 8 and 9, 20:17:20–42,
around (-2.1, -0.7):

| Goal | Ended after | SLAM map cell under the robot | Global cost under the robot |
|---|---|---|---|
| 7 | 31.8 s, 5.9 m driven, 0.56 m short | occupied | 100 |
| 8 | 2.1 s | free | 99 |
| 9 | 8.2 s | occupied | 99 |

- **The map had an occupied cell under the robot** while the lidar's
  nearest point was 0.4–0.5 m away. A map error, not a wall.
- Each abort was followed by `start_occupied_wait` (TF46.1a). The robot
  moved 0.17 and 0.32 m during goals 8 and 9, and goal 10 was reached.
- All three goals were in unknown cells.
- **Cause (owner, who was watching):** cables caught the robot, and a
  moment later an office chair's wheel was against it, below the lidar.
  Neither is visible to the lidar (`notes.md`, *Hazard: obstacles below
  the lidar plane are invisible*; F37, deferred).
- So the aborts were a physical snag, not a fault of the goal or the
  plan. The close pass at 20:17:22 fits the chair.
- **Not known:** how the occupied cells came to be under the robot. A
  chair pushed aside after its column was mapped would do it; not
  checked.

**The ending (TF46.14, live).** 15 `no_frontier` ticks, reason
`filtered`: 6 large clusters left, `dropped` 98 cells by the clearance
floor and 9 each by the two robot-is-there filters, nothing blacklisted
or rejected. Ended `EXPLORED_DONE` when the patience ran out, as
designed.

**Coverage.** The owner's estimate: about 90% of the space, as in
`thu08` (first given as 80%, then corrected). The cell counts agree:
18,396 known cells and 16,325 free in `thu11`, against 18,836 and 16,521
in `thu08`.

**The 6 clusters left,** on the last snapshot's map:

| Cluster | Cells | Where | Goals passing the exact floor | Passing the old count |
|---|---|---|---|---|
| 1 | 19 | (2.35, -1.79), 0.5 m from the robot | 3 | 8 |
| 2 | 20 | (-0.86, 8.45) | 0 | 0 |
| 3 | 12 | (-2.32, 0.11) | 0 | 0 |
| 4 | 40 | (1.11, -2.20) | 0 | 0 |
| 5 | 10 | (-3.04, 8.08) | 0 | 0 |
| 6 | 15 | (-2.63, 2.56) | 0 | 0 |

- **The exact floor (TF46.17) cost nothing at the end:** 5 of the 6 are
  refused by the old count too. Cluster 1 was where the robot stood.
- By eye on the map, 2, 3 and 5 are gaps in a wall line, 4 a nook about
  0.5 m wide and 6 a small pocket. Not confirmed on the ground.

**The start** (owner): about 20 cm beside a wall, and the robot drove
off. That is outside the monitor's old 0.17 m circle too, so it does not
test the lock; the wall test of TF46.16 is still to do.

**Not checked:** the plans' worst cost against `thu08` (TF46.18); the
goals' clearance.

### TF46.16 wall test (2026-12-04): the monitor passes commands at 2 cm

**Setup:** the robot, `--options "d sl n"` (no explorer, no goal),
map `wall01`. Monitor circle 0.14 m. Commands were published by hand on
`/cmd_vel_smoothed`, the monitor's input, at 10 Hz, so the monitor
decided whether they reached `/cmd_vel`.

| Placement | Gap | Wall from centre | Command | Result |
|---|---|---|---|---|
| Nose-on, front flat to the wall | 2 cm | about 0.168 m | `linear.x` −0.05 | backed off, smooth |
| Side-on, flat parallel to the wall | 2 cm | about 0.168 m | `linear.x` +0.05 | drove along the wall, smooth |

**Reading:** in both placements the wall was inside the old 0.17 m circle
and outside the new 0.14 m one, and the command passed. The lock that
ended `thu10` did not occur.

**How it was judged:** by eye (owner): the robot moved, without
stutter, and an echo of `/cmd_vel` showed the command coming out of the
monitor. Neither the echo nor the monitor's state was saved.

**Not tested:**

- A 1 cm gap, or a corner toward the wall (0.16 m from the centre). Both
  are still outside 0.14 m.
- Turning in place beside the wall. At 2 cm the corners clear by about
  8 mm; at 1 cm they do not.
- An explore goal from this start. See below.

**Why not an explore goal, as the step first said:** 2 cm off a wall the
wall is inside the costmaps' 0.17 m footprint, so Nav2 counts the start
as in collision (`notes.md`, *Bug 2*). A freeze there would not say
whether the monitor was the cause. That start is F29's question.

### TF46.5 the stage R gate (2026-12-04): passed, with caveats

**Decided (owner, 2026-12-04): the gate passes** on runs `thu08` and
`thu11`.

| Criterion | `thu08` | `thu11` |
|---|---|---|
| Ended on its own | yes, `NO_TARGETS_BLOCKED` | yes, `EXPLORED_DONE` |
| Ended by the cause-2 stall | no | no |
| Ending explained | by replay: the 0.37 m floor refused all 8 clusters | in its own telemetry: the floor dropped 98 cells, 6 clusters left |
| Goals | 15 of 17, 2 stuck | 11 of 14, 3 aborted, 0 stuck |
| *"Start occupied"* lines in the launch log | 0 | 21 |
| `start_occupied` telemetry rows | 0 | 3 |

**Caveats:**

- **`thu11` had *"Start occupied"*,** 21 log lines, all in the cable and
  chair episode (goals 7 to 9). The robot recovered through the
  fresh-map wait (TF46.1a) and reached goal 10. F46's expected output 2
  said `0`; it is reworded to allow a recovered one.
- **The runs are not the same build.** `thu08` ran before TF46.14, 16,
  17 and 18; only `thu11` is the finished configuration.
- **`thu08`'s ending was explained by replaying its snapshots,** not by
  the `rejected` lists, which were empty.
- **Operator help in `thu11`: not recalled** (owner). If the robot was
  freed by hand from the cables or the chair, that run had help.
- Whether the rooms and furniture matched F46's *How to Demo* setup is
  not recorded.

**Logs counted:** `~/.ros/log/2026-12-03-17-21-09-*` (`thu08`) and
`~/.ros/log/2026-12-03-20-13-56-*` (`thu11`), matched to the runs by
start time.

**Still open in F46:** TF46.6 (I21 not updated), TF46.15 (the
path-distance run), TF46.18 (plan costs), and the unsettled values of
TF46.7, 8 and 11.

### Run `fri01` (2026-12-04, 11:28–11:32): first run with path distance on

Fresh map, all on the robot, `--options "d sl n e vo"`. `session_start`
records `use_path_distance: true`: the flag was live (TF46.15, TF30.11).
**No bag was recorded** (`~/bags` has no `fri01`), so there is no scan,
costmap or velocity record for this run.

| | `thu08` | `thu11` | `fri01` |
|---|---|---|---|
| Path distance | off | off | **on** |
| Goals sent | 17 | 14 | 13 |
| Reached | 15 | 11 | 11 |
| Stuck | 2 | 0 | 0 |
| Aborted | 0 | 3 | 2 |
| Goals sent to an unknown map cell | 10 | 5 | **0** |
| Duration | 358 s | 232 s | 242 s |
| Known cells at the end | 18,836 | 18,396 | 18,670 |
| Outcome | `NO_TARGETS_BLOCKED` | `EXPLORED_DONE` | `EXPLORED_DONE` |

**No goal went to an unknown cell.** Each goal's cell was read from the
map stored with its decision record. That is the fault behind `thu08`'s
goals 12 and 13, and all three of `thu11`'s aborted goals were unknown
cells too.

**Path against straight line.** Mostly within 10%. The largest gap was
goal 9: 6.21 m straight, 7.46 m by path. It was reached.

**The two aborts were one episode,** goals 10 and 11, 11:31:16–55, with
the robot at about (-2.85, 0.85):

- Goal 10 aborted after 24.6 s, goal 11 after 5.1 s. Each was followed
  by `start_occupied_wait`; goal 12 was then reached.
- The launch log has 14 *"Start occupied"* lines.
- **Cause (owner, who was watching):** the robot hit a leg the lidar
  could not see. The same kind of snag as `thu11`'s episode at
  (-2.1, -0.7); F37 is the cure. With no bag it cannot be checked
  further.

**The ending.** 14 `no_frontier` ticks, reason `filtered`, then
`EXPLORED_DONE`. Last tick: 15 large clusters, nothing blacklisted or
rejected, `dropped`: 222 cells `no_path`, 45 by the clearance floor, 1
by `min_frontier_dist`. 9 clusters had no reachable cell at all.

- **This is the first run ended by `no_path`** as a settled refusal
  (agreed 2026-12-04).
- The 222 cells are looked at in the next section.

**Operator help:** none; the owner did not touch the robot.

**Coverage (owner's estimate):** about 85%, against about 90% for
`thu08` and `thu11`. The cell counts do not show a drop (table above).

### Replay of the `fri01` end: path distance did not end the run early

The two `no_target` snapshots, picked again with the run's own tuning,
once with path distance on and once off. Both snapshots agree.

| Path distance | Goal | Settled | `dropped` |
|---|---|---|---|
| on (as run) | none | yes | `no_path` 222, clearance floor 45, `min_frontier_dist` 1 |
| off | none | yes | clearance floor 250, `min_frontier_dist` 18 |

- **With the flag off the run would have ended at the same point,** with
  the same outcome. The clearance floor refuses what `no_path` refused.
- The replay with the flag on gives the recorded counts exactly.

**What the 222 `no_path` cells are.** For each of the 15 large clusters,
the unreached cells split by why the path pass does not reach them:

- **205 are within the robot's radius (0.17 m) of a wall, or not free.**
  The robot cannot stand on them, so the pass never enters them.
- **17 are passable but cut off** from the robot: a pocket behind a gap
  narrower than the robot. They lie in clusters 2, 10, 11, 13, 14 and 15.
- 6 clusters keep some reached cells (1, 5, 6, 8, 9, 12); those cells
  are the ones the floor and `min_frontier_dist` refuse.
- The 9 clusters with no reached cell have at most 0.29 m of clearance
  anywhere, and 5 of them at most 0.09 m: strips along walls.

**So `no_path` mostly means "the frontier cell is against a wall",** not
"a room the robot cannot get to". Only 17 of 222 cells are the second
kind.

**Not checked:** on the ground, what clusters 14 and 15 are. Their
nearest reached cell is 0.70 and 0.86 m away, the furthest of the 15.
They are at (4.40, 2.54) and (-1.49, 3.75).

**How:** two throwaway scripts using `decode_context`,
`FrontierAlgorithm` and `path_distance_field` on the snapshots file; not
kept in the repo.

### TF46.18 plans against walls: `thu11` a little further off than `thu08`

**Cost is not the measure.** `thu11` ran with global
`cost_scaling_factor` 3.0 and `thu08` with 4.0, so the same spot costs
more in `thu11`. By cost `thu11` looks worse (first plans: mean 26.8
against 18.6; 20% of poses at cost 50 or more against 6%), and that says
nothing about where the plans ran.

**Distance is.** For the first plan of each goal: metres from each pose
to the nearest lethal cell of the global costmap published just before
it. The first and last 0.4 m of each plan are left out, since the robot's
start and the goal are not the planner's choice. Plans under 0.8 m have
no middle and are not counted (3 in `thu08`, 2 in `thu11`).

| Middle of the first plans | `thu08` (multiplier 3.0, factor 4.0) | `thu11` (5.0, 3.0) |
|---|---|---|
| Poses | 652 | 550 |
| Median distance | 0.49 m | 0.50 m |
| 10th percentile | 0.29 m | 0.36 m |
| Under 0.40 m | 20.6% | 13.5% |
| Under 0.30 m | 10.7% | 7.1% |
| Under 0.25 m | 4.8% | 4.5% |

- **The close end moved out:** the nearest tenth of poses went from
  0.29 m to 0.36 m, and a third fewer poses are under 0.40 m. The median
  did not move.
- **Every pose under 0.25 m belongs to a faulty goal, in both runs.**
  `thu08`: goals 12 and 13, the unknown cells behind a wall. `thu11`:
  goals 7, 8 and 9, the cable and chair episode, where the map had
  occupied cells under the robot. Leaving those out, the closest any
  plan's middle ran was 0.32 m in `thu08` and 0.25 m in `thu11` (goal
  10, straight after the episode); next closest in `thu11`, 0.35 m.
- **Limits:** one run each, different goals, so this is a shift in the
  same direction as intended, not a measured effect of the two values.
  Distance is to the cell, not to the wall's face (up to 0.03 m long).
- **Check on the method:** worst cost per goal for `thu08` gives 96 for
  goals 12 and 13, 99 for goal 2 and at most 72 for 13 of the others, as
  in *Bag `thu08`*. Goal 1 reads 96 here, 86 there; the window of plans
  counted differs.
- `fri01` has no bag, so it adds nothing here.

**How:** throwaway scripts on the bags' `/plan` and
`/global_costmap/costmap`, goal windows from the telemetry; not kept in
the repo.
