# Design: fixing the pass 1 frontier scorer, in measured stages

Date: 2026-11-27, trimmed 2026-11-28, revised 2026-11-30 against the 11-24
robot run (section 3, *What the 11-24 run showed*), 2026-12-01 against
the two 11-30 runs (*What the 11-30 runs showed*), and **2026-12-02 against
the 12-01 and 12-02 runs, which changed the stage order** (section 3, *What
the 12-01 and 12-02 runs showed*; section 9, decision 7)

Status: decisions 1–6 agreed 2026-11-30 (section 9). **The order was revised
and confirmed on 2026-12-02 (decision 7).**

- **Built:** stage A and C3 (F41); B1 (F30, flag off); **A4 (F45,
  2026-12-02), with its first robot run** (`f45run1`,
  `TF45-results.md`).
- **Next:** stage R, finish a run. The first run confirms R1's cause and
  shows a second one: the controller commanding zero near an obstacle.
- **Waiting for stage R's gate:** every live step that needs a complete run
  (TF41.8, TF41.9, TF30.11) and B2.
- **On hold:** B3, C2, C4 and D, until pass 1 is shown to need them. C1's
  node half may be pulled into stage R (see there).

This is the pass 1 part of `design-survey.md`: lidar frontier exploration
that gets walls and openings.

"The review", "the room design" and "the camera design" below are notes
deleted on 2026-11-28. Their conclusions are in `design-survey.md` §9, their
verified facts in `notes.md` (*Exploration facts*), and the originals in git
(`2c494e9`).

## 1. Summary

**Fix the scorer first, then add a small, forgiving memory. Don't build rooms
or a camera judge.**

The review found that the robot does not run the parameters the two designs
assumed. Reading the scorer with the robot's real parameters gives a simpler
and likelier cause of P1 (back-and-forth) than missing room structure. It is
explained in section 3.

The plan has six stages. Each one is small, has a test, and must show a gain
before the next starts:

- **A. Measure.** A per-goal report from telemetry, and a record of each
  decision so a new scorer can be replayed on old maps. **A4, added
  2026-12-02:** record why a run ends.
- **R. Finish a run** (added 2026-12-02, placed before B2). No robot run has
  yet ended because the area was explored; each was cut short by a stall, a
  wedge or a blocked ending. A better pick does not help a run that cannot
  finish, and stage B's gate cannot be measured on runs that stop early.
- **B. Memoryless scorer.** Path distance, a cost in metres with no min-max
  normalisation, and a filter that ignores small enclosed unknown pockets.
- **C. Interface.** A ranked candidate list, goal-result hooks, a timeout
  ceiling (pulled forward, built with A), and an optional goal heading.
- **D. Small memory.** Park stubborn frontiers with a freshness guard, so they
  are never lost, only put off. A final sweep retries them.
- **E. Not built here.** Room-led driving on a partial map, a camera judge, a
  global depth layer. Rooms are found after pass 1 instead (`design-survey.md`).

## 2. The tradeoffs

### Information gain against travel cost

- Frontier exploration trades *how much a goal reveals* against *how far it
  is*. Today's scorer measures neither: it uses straight-line distance and
  gives no weight to cluster size.
- With a 10 m, 360° lidar, one stop reveals most of a room. Driving the
  perimeter (room design) spends travel for little new information. **Travel
  cost by path is the term that matters most.**

### Memory against map deformation

- Memory (visited gaps, room graphs, verdicts) helps avoid repeat visits.
  But `slam_toolbox` loop closure moves the map, so stored map points drift.
- **Rule chosen:** recompute everything from the current map each tick. Keep
  only a small advisory memory whose worst failure is an extra visit, never a
  lost frontier.

### Closing gaps against completeness

- Closing a gap for good stops P2 churn but can lose a real doorway.
- Parking keeps the gap and puts it last. It costs one retry per parked gap at
  the end, in return for never ending "done" with a missed room unreported.
- **Chosen: park, never delete.** A memoryless filter handles the clearest
  case: small unknown pockets sealed by known cells (section 4, B3).

### Geometry against the camera

- The camera could rank candidates, but the review showed its useful range
  (within 3 m, in line of sight) holds only gaps the lidar already failed on.
  A missed door loses a room; a VLM needs the wifi link that I19 shows is
  strained.
- **Chosen:** geometry decides. The camera is used only for low obstacles
  (F37, local costmap) and, optionally, for saving arrival images to study
  later.

### Scorer quality against Pi compute

- Path distance needs a Dijkstra pass over free cells. Pure Python on the Pi
  may cost hundreds of milliseconds per decision **[unverified]**.
- Decisions run only between goals, at 1 Hz, so a few hundred milliseconds is
  acceptable. Stage C removes the up-to-8 repeat detections per tick, which
  more than pays for it.

## 3. A likelier cause of P1, from the code

Read with the robot's parameters (`EXPLORER_PARAMS` in
`dome_nav/launch_units.py`): `preferred_goal_distance` 2.0 m, `w_distance` 1.0,
`w_clearance` 1.0, `frontier_buffer_cells` 0, `min_frontier_size` 10.

`select_cell` in `dome_nav/frontier_explorer.py` min-max normalises each
scorer across all surviving cells, then adds them. Two effects follow.

### The distance term weakens as the map grows

- The distance column is `|d - 0.3 - 2.0|`, scaled by its spread across every
  frontier cell in the map.
- In a small map the spread is a few metres, so a 2 m difference matters. In a
  house the farthest frontier may be 10 m away, and the same 2 m difference
  shrinks to 0.2.

### Clearance then outweighs distance

- The clearance column runs from the most open cell (0) to the tightest (1).
  With equal weights, an open frontier across the house beats a near one in a
  corridor.
- Worked example, derived from the code, **not seen in logs**: cell A is
  2.3 m away with 0.3 m clearance, and cell B is 7 m away with 1.5 m
  clearance. Say the farthest frontier is 10.3 m away, which sets the distance
  spread to 8 m, and A and B are the tightest and most open cells. Then A costs
  0 + 1.0 = 1.0 and B costs 4.7 / 8 + 0 = 0.59. **The robot drives 7 m past a frontier 2.3 m away.**
- Frontiers next to walls and in corridors, the "dirty corners", lose to open
  space and are left for later. That matches P1, and also the later return to
  them (P2).

### Other code-level contributors

- **Straight-line distance** can pick a frontier through a wall (F30).
- **The goal nudge** pulls 0.3 m straight toward the robot, which can put the
  goal across a wall from its frontier (`nudge_toward_robot`).
- **Buffer 0** puts goals on the free cell next to unknown space, at the edge
  of what Nav2 can plan to.
- **Cluster size plays no part.** A 10-cell crack and a 2 m doorway have the
  same pull.

This is a hypothesis. Stage A tests it on recorded maps before anything
changes on the robot.

### What the 11-24 run showed

From `~/.dome/telemetry/explore-2026-11-24-f38demo.jsonl` on the robot (17
goals). This note was first written without it.

- **4 reached,** at 0.9–2.3 m, in 12.8–20.9 s. That is about 0.05–0.15 m/s
  door to door, a third of `vx_max` (0.4) or less.
- **8 timed out** at the fixed 25 s, at 1.7–4.8 m. At that speed almost
  nothing over 2 m can finish in 25 s.
- 2 aborted; 3 stuck at one pose, which fired the I14 wedge stop.
- **No long jumps.** The farthest goal was 4.8 m. The map was small, so this
  does not rule section 3 out, but it did not show it either.
- The Pi's load average was 6.7 on 4 cores (`history.md`). The slow driving
  may be a starved controller, not the scorer. **[cause unverified]**

**Conclusion:** in this run the failures were about time, not goal choice.
The timeout fix (C3) comes first; section 3 stays a hypothesis for A3.

### What the 11-30 runs showed

Two short robot runs with F41 built, `f41demo1` (7 goals) and `f41demo3`
(9 goals). The detail is in `TF41.8`.

- **Replay is faithful.** The live scorer reproduces all 16 recorded picks.
- **One jump,** goal 7 of `f41demo3`, 5.79 m away. With `w_clearance` 0 the
  pick is 2.27 m away, so clearance caused it in replay. **One case; the
  hypothesis is supported, not settled.**
- **On the other goals clearance moves the pick only a little,** between
  1.28 m nearer and 1.22 m farther in `f41demo3`.
- **`no_clearance` removes two things.** Setting `w_clearance` to 0 drops the
  clearance scorer and also the clearance floor filter (`build_registry`), so
  some of its picks may be cells too close to a wall to use. F30 adds a
  replay scorer that keeps the floor (TF30.7).
- **The metre cost can pick a goal inside Nav2's goal tolerance.** Its pick
  for goal 7 is 0.38 m from the robot. The 0.5 m minimum is tested on the
  frontier cell, and the goal is then nudged 0.3 m nearer. That is the
  loop-in-place case of section 7. **B2 must apply the minimum to the nudged
  goal.**

### What the 12-01 and 12-02 runs showed

Two longer robot runs, `f41full2` (15 goals, 408 s) and `f41full3-3`
(11 goals, 360 s). Detail: `process/04-tasks/results/TF41-results.md`, third
and fourth results.

**On the scorer, section 3 holds:**

- **Four jumps of four are clearance-caused in replay** (three in
  `f41full2`, one in `f41demo3`). Without the clearance bonus each pick is
  0.9–2.5 m away, not 4–7 m. The one jump in `f41full3-3` was not checked.
- **Two of `f41full2`'s three jumps then failed,** so a jump costs more than
  the drive.
- **Without clearance the pick sits at 2.0 m on 11 of 15 goals:** that is
  `preferred_goal_distance`, not the nearest frontier. B2 retires it.
- **`metre_cost` picks inside the 0.5 m goal tolerance on 6 of 15 goals.**
  The minimum distance must be tested on the inset goal (already in B2).

**On what ends runs, nothing in stage B applies:**

| Run | How it ended | Cause |
|---|---|---|
| `f41demo3` | *"Start occupied"* wedge | start-in-inflation (I17, F29) |
| `f41full2` | *"Start occupied"* at a low barrier | an obstacle below the lidar (F37) |
| `f41full3-3` | `NO_TARGETS_BLOCKED` with usable frontiers left | suspected: candidates rejected by the costmap (I20) |

- **Stalls with nothing in the way** (I21): in `f41full3-3` the robot did
  not move for two whole goals. Goal 11 started 0.20 m from a mapped wall,
  against a 0.17 m `robot_radius`.
- **The goal tolerance parks the robot badly.** Goal 10 had 0.47 m of
  clearance, but with `xy_goal_tolerance` 0.5 m it counted as reached 0.24 m
  short, at that 0.20 m spot. The clearance floor is tested on the goal
  cell, not on where the robot may stop.
- **A blocked ending does not say why.** The node drops a candidate that is
  lethal in the global costmap or outside it, and blocks 0.5 m around it for
  that tick; none of that is recorded.
- **4 of 11 goals ended stuck** in `f41full3-3`; 5 of 15 aborted in
  `f41full2`.

**Conclusion:** the scorer hypothesis is supported and B2 is the right
scorer change. But the runs are ended by navigation and by the node's goal
handling, as section 8's second risk warned. **Finishing a run comes first.**

## 4. The plan

### Stage A — Measure (no behaviour change)

**A1. Goal report from telemetry.** A pure-Python tool,
`tools/explore_report.py`, reads `~/.dome/telemetry/explore-*.jsonl` and prints
one row per goal:

- distance, status, elapsed time, robot position;
- a **jump** flag: this goal is over 4 m from the previous one while a frontier
  within 2 m was available (needs A2's decision record);
- a **revisit** flag: within 1 m of an earlier goal, two or more goals back;
- per session: time, goals reached and failed, jumps, revisits, outcome.

Run it on the 2026-11-23 and 11-24 robot runs first; the 11-24 file is on
the robot. Test: fixture JSONL files with known jumps and revisits.

**Needed first:** `goal_result.robot_xy` is `null` on every timeout (8 of 17
rows on 11-24), because `check_goal_timeout` passes `None`. A small bug fix,
with a test.

**A2. Decision record.** At each `goal_sent`, write the map snapshot (zlib
grid plus `MapInfo`, a few kB) and the top 5 candidates with each score
component. The files go next to the telemetry file.

- That makes **decision replay** possible: run any scorer on the same map and
  robot pose, and see what it would have picked.
- Replay avoids the simulator-fidelity problem from the review (§10). It cannot
  show closed-loop effects; Gazebo and the robot do that.
- Test: a round trip of write, read and replay gives the same pick as live.
- **Alternative:** a rosbag with `/map` holds the same maps. Then A2 logs only
  the candidates and their score components. The snapshot is kept for now
  because it is written on every run, and a bag only when one is recorded.

**A3. Check the section 3 hypothesis.** Replay the recorded decisions with
`w_clearance` 0 and with B2's metre cost. Count how often the pick changes and
how much nearer it is by path. **If replay shows no jumps caused by
clearance, stage B2 is reworked before it is built.**

**A4. Record why a run ends (added 2026-12-02; no behaviour change).**

- On `goal_sent` and `no_frontier` rows, the candidates the node rejected:
  position, reason (`lethal` or `outside_costmap`) and cost.
- A snapshot of the map and the global costmap on a goal that was not
  reached, and on the first and last tick of a no-target streak.
- One recorded run with velocity commands and the local costmap (the
  exploration-failure bag in `notes.md`), for the stalls.
- These are stages 2 and 4 of the telemetry design
  (`dome_telemetry/process/02-doc/design-telemetry.md`), which also fixes
  the repeated `session_end` (I29).
- Tests: a rejected candidate appears in the row with its reason; a snapshot
  is written on a failed goal and not on a reached one.

### Stage R — Finish a run (added 2026-12-02)

**Each item is tied to one observed ending and is built only when A4's
record confirms the cause.** Until then these are candidates, not designs.

**R1. Do not leave the robot inside the inflation ring.** Two ways, to be
chosen from A4's evidence:

- *Prevent it:* require clearance over the whole area where Nav2 may stop,
  not only at the goal cell. With the tolerance at 0.5 m that rules out most
  goals near walls, so it probably means a smaller `xy_goal_tolerance` as
  well. Section 7 explains why that also affects the minimum goal distance.
- *Cure it:* an escape that backs out of an occupied start (F29, deferred).
- Suspected cause of I21's goal 11 and of the `f41demo3` ending; I17 is the
  phantom-obstacle form of the same wedge.

**R2. A blocked ending only when nothing is reachable.**

- If A4 shows candidates being rejected by the costmap while usable cells
  remain, the node should try further cells before giving up, and a rejected
  candidate should not block 0.5 m around itself.
- This is the node half of C1 (ranked candidates), pulled forward.
- I20 tracks it. The report must then say which frontiers were left and why.

**R3. Obstacles below the lidar** are F37, outside this note. Until F37
exists, runs are made with the floor cleared.

**Stage R gate.** Two robot runs in a row, in the same rooms, end without
operator help. Each ends `EXPLORED_DONE`, or blocked with every remaining
frontier explained in the record.

### Stage B — A memoryless scorer

**B2 and the live steps of B1 start after stage R's gate.** B2 is behind a
flag and can be checked in replay at any time; it is not switched on on the
robot until runs finish.

Each item is opt-in behind a `FrontierParams` flag until it is shown on the
robot, as F15 and F30 already planned.

**B1. Path distance (revive F30).**

- One Dijkstra pass per decision from the robot cell, over free cells with
  clearance at least `robot_radius` (from the existing `clearance_field`).
  Unknown and occupied cells are impassable; diagonal steps cost √2.
- Candidates the pass doesn't reach are dropped, so through-wall picks stop.
- If the robot cell is not free, snap to the nearest free cell within 0.3 m,
  else fall back to straight-line distance for that tick.
- **Nudge along the path**, not along the straight line: the goal is the path
  cell 0.3 m back from the frontier cell.
- Tests: through-wall frontier dropped; corridor path length within 5% of the
  true length; snap and fallback; nudge stays on the same side of a wall.

**B2. A cost in metres, no min-max normalisation.**

`J = L + w_c * max(0, c_ref - c) - w_g * min(g, g_cap)`

- `L`: path length to the goal (m).
- `c`: clearance at the goal (m). `c_ref` 0.4 m, `w_c` 1.0, so a cramped goal
  costs at most about 0.2 m extra. Clearance is a tie-breaker, not a pull.
- `g`: cluster length (m, cells × resolution). `g_cap` 2.0 m, `w_g` 0.5, so a
  big opening is worth at most 1 m of extra travel.
- `preferred_goal_distance` is retired (0); `min_frontier_dist` stays at
  0.5 m, for the reason in section 7. It is tested on the nudged goal, not
  the frontier cell (section 3, *What the 11-30 runs showed*).
- Constants are starting values for replay (A3), not tuned.
- **Why metres:** every term keeps its meaning however large the map gets. The
  scale problem from section 3 can't come back.
- Tests: the section 3 example picks A; a large cluster wins only within its
  capped bonus; adding a far frontier does not change the pick.

**B3. Ignore small enclosed unknown pockets.**

- Label 4-connected unknown components once per tick. A component is
  *enclosed* if it does not touch the grid border.
- A frontier cluster whose only unknown neighbours are enclosed pockets
  smaller than 0.3 m² (120 cells) is dropped as a candidate. It is still
  listed in the exhaustion report.
- Why it is safe: an enclosed pocket is sealed on every side by known cells,
  so a 0.3 m² pocket cannot hide a passage to a room. Unknown space beyond a
  door joins the large outer unknown and is kept.
- Why it helps P2: dirty corners, lidar shadows behind table legs and cracks
  along walls are exactly such pockets.
- Risk: a map hole from glass or a dark surface next to a real opening. It
  touches the outer unknown, so it is kept. Not proven; replay checks it.
- Tests: pocket dropped; same shape touching the border kept; pocket of
  121 cells kept; a doorway into a large unknown region kept.

**Stage B gate.** In replay, B1+B2+B3 must remove most jump flags from A1. In
Gazebo (both worlds, 3 runs each) and on the robot (2 runs), **time to 95% of
final known area falls by at least 20%, failed goals halve, and no room is
missed**.

### Stage C — Interface and node changes

These are needed before any memory (stage D) and are useful by themselves.

**C1. Ranked candidates.** `next_goal` may return a ranked list of up to 8
goals, each with its path length. The node checks them in order (bounds,
lethal) and sends the first that passes. One detection per decision instead of
up to 8. `GoalDecision.new_goal(xy)` stays valid for simple algorithms such as
`hello_world_algorithm`.

**C2. Goal hooks.** Optional `on_goal_dispatched(goal)` and
`on_goal_result(goal, status, reason, robot_xy, elapsed_s, map_stamp)`. Status
is one of reached, aborted (with Nav2 error code), timeout, no_progress,
rejected, start_occupied. The node keeps its blacklist; the algorithm may keep
its own records.

**C3. Goal timeout as a ceiling. Pulled forward: build with stage A.**

- The node already abandons a goal after 20 s without progress
  (`check_stuck`, `STUCK_T_S`). So the fixed 25 s `GOAL_TIMEOUT_S` mostly
  kills goals that are still moving.
- **Change:** the timeout becomes a generous ceiling,
  `timeout = 30 + L / 0.1` seconds. 0.1 m/s is the speed measured on 11-24,
  not `vx_max`. A 2 m goal gets 50 s and a 4.8 m goal 78 s. `L` is path
  length, or straight-line distance until B1 exists.
- The stuck detector stays the main way a hopeless goal ends.
- The first draft, `max(25, 15 + 2 * L / 0.4)`, gave 25 s for every goal
  under 2 m and 39 s at 4.8 m. Too short at the measured speed.
- Constants are starting values; revisit when the robot drives faster.
- Tests: the formula; a goal still making progress past 25 s is not
  abandoned; a goal with no progress still ends at 20 s.

**C4. Goal heading, optional.** Face from the goal toward the frontier
centroid. It gives arrival images a meaningful direction, and the final turn
usually exceeds `minimum_travel_heading` (0.5 rad), so `slam_toolbox` adds a
scan at the goal. Off by default: it adds a rotate at every goal, and its cost
in time is unmeasured.

### Stage D — A small, forgiving memory

**D1. Park stubborn frontiers.**

- A record per frontier: centroid, cell count, visits, failures. Rebuilt into
  current clusters each tick by matching: centroid within 0.75 m and size
  within a factor of 2. Loop-closure drift below about 0.5 m stays matched
  **[drift size unverified]**.
- **Freshness guard.** A visit counts only when judged on a `/map` stamped
  after arrival. With `map_update_interval` 10 s, that may need one tick of
  waiting, so the judgement is deferred, not the next goal.
- A visit is *unproductive* if the matched cluster shrank by less than 20%.
- Park a frontier after **two unproductive visits or two navigation
  failures**. Parked frontiers stay in the candidate list with
  `J + 10 m`, so they come last but are never removed.
- Reopen (clear the counters) when the matched cluster grows by 50% or more.
- **Final sweep:** when only parked frontiers remain, each gets one attempt
  from a viewpoint goal (D3). Then the session ends.
- **Report.** The session end lists every parked frontier with its reason.
  "Done with gaps" is reported apart from "done" and "blocked"; in telemetry
  and the result text first, as an `ExploreArea` result code only if
  `dome_nav_msgs` is changed (section 9, decision 4).
- Why it is safe: a wrong match or a stale record costs one extra visit or one
  late retry, never a lost frontier.
- Tests: park after two unproductive visits; no park when the map is stale;
  reopen on growth; final sweep tries each parked frontier once; drifted
  cluster still matches; report lists reasons.

**D2. Travel-direction continuity, experimental.** A penalty of
`0.5 * (1 - cos θ)` metres, where θ is the angle between the last travel
direction and the first leg of the path to the candidate. Built only if
replay after B still shows straggler returns. The review's objection to the
"distance to last goal" term stands: after B1 it repeats path distance.

**D3. Viewpoint goals for the final sweep.**

- For a parked frontier, choose a reachable free cell within 1.5 m of its
  centroid, with clear line of sight on the current map to at least half its
  cells, and at least 0.5 m from every earlier goal for it. Lowest path length
  wins.
- Used only for final-sweep retries, where the normal goal has already failed
  twice. Section 7 says why it is not the default.
- Tests: the viewpoint has line of sight; it avoids earlier goals; no
  viewpoint found means the frontier is reported, not retried.

### Stage E — Not built in pass 1

- **Room-led driving on a partial map** (segmentation, perimeter and interior
  phases during exploration). Rooms are found after pass 1, on the finished
  map, and the coverage drive is pass 2 (`design-survey.md` §3).
- **A camera judge in goal ordering.**
- **A global depth obstacle layer.** It risks I17. F37 stays local-costmap
  only, done separately, after measuring sensor heights on the robot.

## 5. Evaluation

Every comparison uses the same metrics, from A1's report:

- **whether the run finished without operator help, and how it ended**
  (added 2026-12-02; the other metrics mean little on a run cut short);
- **time to 95% of final known area** (main metric), total time, distance;
- goals reached and failed, jumps, revisits;
- parked frontiers at the end, and whether any room was missed (checked by
  eye against the world or the house);
- decision time on the Pi, median and worst.

Each stage is compared with the one before it: Gazebo, both worlds, 3 runs
each, and the robot, 2 runs in the same rooms. Nav2 noise makes single runs
misleading.

**Compute budget:** a decision under 0.5 s on the Pi for a 12 × 12 m map at
0.05 m. If B1 misses it, the options are a coarser 0.1 m grid for the path
pass, or allowing numpy in the pure modules (section 9, decision 3).

## 6. Order of work and suggested features

Revised 2026-12-02. **Features that are not filed have no number here:** a
number is taken when the feature is filed, as the repo rule says. Earlier
versions of this table reserved numbers, and each one was taken by other
work first.

| Order | Stage | Work | Feature |
|---|---|---|---|
| done | A1–A3, C3 | Goal report, decision record, replay, timeout ceiling | F41 (built; live steps wait for stage R) |
| done | B1 | Path distance, path nudge | F30 (built, flag off; live step waits for stage R) |
| 1 | A4 | Rejected candidates, costmap snapshots, one bag run | F45 (done 2026-12-02) |
| 2 | R1, stall | Start-occupied wedge; diagnose the zero-command stall | F46 (built 2026-12-02; the two gate runs are open) |
| later | R2 | Blocked ending | not filed; not seen since F45 |
| 3 | B2 | Metre cost, minimum distance on the inset goal | not filed |
| on hold | B3 | Pocket filter | not filed |
| on hold | C1 (rest), C2, C4 | Ranked list, hooks, heading | not filed |
| on hold | D1–D3 | Parking, final sweep, continuity, viewpoints | not filed (absorbs F28's reason tags) |

- **F37** (low obstacles) runs in parallel and is unchanged; it is R3.
- **D1 is the first of the held stages to look at again.** I24 (goals
  returning to the same hard frontier) is what parking is for, but it has
  no numbers behind it yet. A4's record will show how often it happens.
- **I19** (wifi) does not block any of this.

## 7. Two choices explained

### Why the minimum goal distance stays at 0.5 m

- Nav2's `xy_goal_tolerance` is 0.5 m (`nav2_params_explore_real.yaml`). A goal
  closer than that is "reached" without the robot moving.
- `slam_toolbox` adds a scan only after 0.5 m or 0.5 rad of movement
  (`minimum_travel_*` in `mapper_params_online_async.yaml`). A goal reached
  without moving changes nothing on the map, and the same frontier is picked
  again.
- So below 0.5 m the robot can loop in place. Dropping the minimum needs a
  smaller goal tolerance first, which is a Nav2 change outside this plan.

### Why viewpoints are not the default goal

- Frontier cells lie on the known/unknown boundary, so driving to one reveals
  new space. With a 10 m lidar, most of a frontier is resolved on the way.
- A viewpoint search costs line-of-sight ray casts per candidate on top of the
  path pass, on the Pi, at every decision.
- Where it pays is the stubborn gap the normal goal already failed on. D3
  uses it there.

## 8. Risks

- **The section 3 hypothesis may be wrong.** A3 exists to find out cheaply;
  if replay shows another cause, B2 changes before it is built.
- **P2 is probably mostly navigation**, not goal choice. The 11-24 run
  supports this (section 3): slow driving and the fixed timeout, on a loaded
  Pi. C3 and the A1 report separate these. No scorer fixes a goal Nav2 cannot
  reach, and **lowering the Pi's load may gain more than any scorer change**.
  **This risk has since been borne out** (2026-12-02): four robot runs with
  F41 built, none finished, none ended by goal choice. Stage R is the answer.
- **Stage R's causes are suspected, not confirmed.** A4 comes first so that
  R1 and R2 are built against a record, not a guess.
- **A smaller goal tolerance may slow every goal:** the robot has to settle
  closer, on a loaded Pi. Measure it before keeping it.
- **P3 is outside this plan.** Only F37 helps with low obstacles.
- **Replay flatters.** It shows the pick, not what happens after it. Gate
  decisions on Gazebo and robot runs, not replay alone.
- **Path distance on a patchy map** treats unknown as impassable, so a frontier
  reachable only through unmapped space looks unreachable. It is a frontier
  next to the robot's known space, so the nearer frontier gets picked first;
  watch for "blocked" endings with unreached clusters.

## 9. Decisions (1–6 made 2026-11-30, 7 on 2026-12-02)

1. **Stage order accepted.** A comes before any scorer change, and the
   timeout ceiling (C3) is built alongside A.
2. **F30 is revived for B1 only.** It is not folded into the B2/B3 feature.
3. **No numpy in the pure modules yet.** If pure Python misses the Pi budget,
   try a coarse grid first.
4. **"Done with gaps" goes in telemetry and the result text first.** An
   `ExploreArea` result code (a `dome_nav_msgs` change) only if `dome_mission`
   needs it.
5. **No arrival images saved for now.**
6. **The timeout is the ceiling in C3,** `30 + L / 0.1` seconds, not a larger
   constant.
7. **Order revised 2026-12-02, confirmed by the owner the same day.** A4, then
   stage R, then B2. Decision 1's rule is kept: measure before changing.
   What changed is what is measured next: why runs end, not how goals are
   picked. B3, C2, C4 and D stay on hold.
