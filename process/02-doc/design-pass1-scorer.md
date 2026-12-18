# Design: fixing the pass 1 frontier scorer, in measured stages

**Version:** 4

**Last edited:** 2026-12-18

Date: 2026-11-27. **Rewritten 2026-12-07** as current state plus plan.
**Cut back 2026-12-18:** the stale-map and look-pass plans moved to their
feature files (F50, F47), and the status below was brought up to date. The
text of 2026-12-07 is in git.

The run-by-run findings that earlier versions carried are in the results
files (`process/04-tasks/results/TF41-results.md`, `TF45-results.md`,
`TF46-results.md`, `TF30-results.md`). The full earlier text of this note is
in git at `4f9f227`.

This is the pass 1 part of `design-survey.md`: lidar frontier exploration
that gets walls and openings. Stage letters (A, R, B, C, D) and the decision
numbers in section 9 are cited from features, tasks and code, so they are
kept.

Claims marked **[unverified]** were not checked against code, logs or
hardware.

## 1. Where it stands

| Stage | What | State |
|---|---|---|
| A1–A3 | Goal report, decision record, replay | Built (F41). TF41.8 and TF41.9 open |
| A4 | Record why a run ends | Built (F45) |
| C3 | Goal timeout as a ceiling, `30 + L / 0.1` s | Built (F41) |
| R | Finish a run | Gate passed 2026-12-04 (F46, closed) |
| B1 | Path distance, path nudge | Built, on by default (F30, closed) |
| R3 | Obstacles below the lidar | **Built** (F37, closed 2026-12-15) |
| — | Denser scans, so the map keeps up | Done (I33 items 1 and 2, closed) |
| — | Don't end on a stale map | F50, low priority, not started |
| — | Look at openings the robot can't enter | F47, **deferred 2026-12-08** by the user: too much time for what it gives |
| — | Drop a goal whose route has gone | Built 2026-12-15 (I38); robot test pending |
| B2 | Cost in metres | **F57, filed 2026-12-18.** The replay of 2026-12-08 kept it (section 4) |
| B3, C1 (rest), C2, C4, D1, D2 | Pocket filter, ranked list, hooks, heading, parking | On hold |

**What is left of this note's plan: B2.** The rank file
(`~/ros2_ws/src/dome2/stack/backlog-rank.md`) is the authority on the order
of features.

## 2. The tradeoffs

These have held through six robot runs and are unchanged.

- **Information gain against travel cost.** With a 10 m, 360° lidar, one stop
  reveals most of a room. Travel cost by path is the term that matters most.
- **Memory against map deformation.** Loop closure moves the map, so stored
  map points drift. Recompute from the current map each tick; keep only a
  small advisory memory whose worst failure is an extra visit.
- **Closing gaps against completeness. Park, never delete.** A frontier may be
  put last; it may not vanish unreported.
- **Geometry against the camera.** Geometry decides. The camera is for low
  obstacles (F37) only.
- **Scorer quality against compute.** Decisions run between goals at 1 Hz, so
  a few hundred milliseconds is acceptable. The decision time with path
  distance on is **[unverified]** on the Pi; the explorer usually runs on the
  VM.

### Where the code breaks "park, never delete" today

- An edge whose goal is under the clearance floor (0.37 m), or that no path
  reaches (`no_path`), is *settled*. When only settled edges remain the run
  ends `EXPLORED_DONE`, and nothing lists them.
- `fri01` ended with 222 `no_path` cells: 205 are frontier cells within the
  robot's radius of a wall, 17 are cut off (`history.md`, 2026-12-04).
- `f11b` and `f11d` ended beside real openings (I32).
- **F47 was to be the cure** (look at each such edge from a safe place, and
  report the ones still not entered). It is deferred, and `look_pass` is off.
- **What stands in for it (I38, 2026-12-15):** `near_frontier_m` 0.5 looks at
  the larger settled edges from close by, and `session_end` and the spoken
  ending give `frontiers_left`.
- **So the rule is still broken** for small settled edges: they are counted
  nowhere.

## 3. The scorer hypothesis (stage B2's reason)

**Still a live hypothesis; B2 is not built.** The scorer still min-max
normalises each column across all surviving cells (`minmax_normalize` in
`dome_nav/frontier_explorer.py`).

The robot runs (`EXPLORER_PARAMS` in `dome_nav/launch_units.py`, read
2026-12-07): `preferred_goal_distance` 2.0, `w_distance` 1.0, `w_clearance`
1.0, `min_frontier_dist` 0.5, `min_goal_dist_m` 0.6, `clearance_margin_m`
0.20, `robot_radius` 0.17, `min_frontier_size` 10, `use_path_distance` true.

### The mechanism

- **The distance term weakens as the map grows.** The distance column is the
  goal's distance from `preferred_goal_distance`, scaled by its spread over
  every frontier cell. In a house the spread is large, so a 2 m difference
  shrinks to a fraction.
- **Clearance then outweighs distance.** The clearance column always spans 0
  to 1, however small the real spread. An open frontier across the house
  beats a near one by a wall.
- **Cluster size plays no part.** A 10-cell crack and a 2 m doorway pull
  equally.

### Evidence

- **Four jumps of four were clearance-caused in replay** (`f41full2`,
  `f41demo3`). Without the clearance bonus each pick was 0.9–2.5 m away, not
  4–7 m. Two of `f41full2`'s three jumps then failed.
- **Without clearance the pick sat at 2.0 m on 11 of 15 goals:** that is
  `preferred_goal_distance`, not the nearest frontier.
- **All of that predates three changes:** path distance on, the clearance
  floor (0.37 m), and the exact clearance field (TF46.17). Each narrows what
  the clearance column can do. `thu11` and `fri01`, made after them, still
  jump once each (section 4, the replay of 2026-12-08).

## 4. The plan

### Moved out of this note

- **Don't end on a stale map:** F50
  (`process/03-features/notdone/F50-no-ending-on-a-stale-map.md`). The slam
  settings (a scan about every 0.27 m) are done and checked on the robot;
  the guard is not built. `current.md` holds the open choice between F50 and
  tuning (`xy_goal_tolerance` or `min_goal_dist_m`).
- **Look at openings the robot can't enter:** F47, deferred
  (`process/03-features/deferred/F47-look-at-narrow-openings.md`, with the
  reasons). It replaced D3.
- **Obstacles below the lidar (R3):** F37, closed. The local costmap marks
  them from depth.

### Stage B — a memoryless scorer

**B1. Path distance: built (F30).** One Dijkstra pass per decision over free
cells with clearance at least `robot_radius`. As built, a cell the pass does
not reach is dropped as `no_path`, **a settled refusal** (TF46.15). The
snap-and-fallback of the earlier design was not kept as written; see
`TF30-results.md`.

**Before B2 is filed: replay `thu11` and `fri01`.** Their decision files were
kept. Count the jumps with today's scorer, and what `metre_cost` would pick.
**If there are no clearance-caused jumps left, B2 is not built**, and
`preferred_goal_distance` is looked at alone. This is A3 again on runs that
finished.

**Replayed 2026-12-08 (`TF41-results.md`, fifth result): clearance-caused
jumps are still there.** One jump in each run, both clearance-caused; so is
every jump checked so far, 4 of 4. **The condition for dropping B2 is not
met.** One caution for B2's design: three other long goals (3.9 to 6.2 m)
shrink under `no_clearance` but not under `metre_cost`.

**B2. A cost in metres, no min-max normalisation.**

`J = L + w_c * max(0, c_ref - c) - w_g * min(g, g_cap)`

- `L`: path length to the goal (m).
- `c`: clearance at the goal (m). `c_ref` 0.4 m, `w_c` 1.0. The floor is now
  0.37 m, so this term is worth at most 0.03 m: **in effect it is gone.**
  Either drop it or raise `c_ref`; replay decides.
- `g`: cluster length (m). `g_cap` 2.0 m, `w_g` 0.5, so a big opening is
  worth at most 1 m of extra travel.
- `preferred_goal_distance` is retired (0).
- The minimum goal distance is already tested on the nudged goal
  (`min_goal_dist_m`, TF46.10).
- Constants are starting values for replay, not tuned.
- **Why metres:** every term keeps its meaning however large the map gets.
- Tests: a near cramped frontier beats a far open one; a large cluster wins
  only within its capped bonus; adding a far frontier does not change the
  pick.

**B3. Ignore small enclosed unknown pockets. On hold.**

- Label 4-connected unknown components once per tick. A component is
  *enclosed* if it does not touch the grid border.
- A cluster whose only unknown neighbours are enclosed pockets under 0.3 m²
  (120 cells) is dropped as a candidate, and still listed in the report.
- Safe because a sealed 0.3 m² pocket cannot hide a passage to a room.
- **It now matters to F47 too:** such pockets would otherwise earn looks.
  F47's 5-cell minimum is its own guard. F47 is deferred, so this waits
  with it.

**Stage B gate (restated 2026-12-07).** The earlier gate asked for failed
goals to halve; the failures then came from obstacles below the lidar, which
no scorer changes (F37 has since dealt with those).

- In replay, B2 removes most jump flags.
- On the robot, 2 runs in the rooms of the baseline (section 5): **no more
  jumps than the baseline, total time and distance no worse, the same rooms
  found, and the run still ends on its own.**
- **The baseline's jump count:** one jump in each of `thu11` and `fri01`
  (the replay above). Runs made since are not counted.
- Gazebo runs are wanted but not required; F30's were waived.

### Stage C — interface and node changes

- **C1. Ranked candidates.** `next_goal` returns up to 8 goals with path
  lengths; the node sends the first that passes. On hold. Its node half
  (R2, the blocked ending) has not been seen since F45, and I20 is closed.
- **C2. Goal hooks.** `on_goal_dispatched`, `on_goal_result`. On hold; needed
  before D1.
- **C3. Timeout ceiling: built.** `GOAL_TIMEOUT_BASE_S` 30 and
  `GOAL_TIMEOUT_SPEED_MPS` 0.1 in `explorer_manager_node.py`. The stuck
  detector (`STUCK_T_S` 20) stays the main way a hopeless goal ends.
- **C4. Goal heading.** On hold. A turn on the spot never adds a scan:
  slam's first check counts distance only (I33, *Cause*). So a goal heading
  has no map benefit.

### Stage D — a small, forgiving memory. On hold

**D1. Park stubborn frontiers.**

- A record per frontier: centroid, cell count, visits, failures. Matched to
  current clusters each tick: centroid within 0.75 m, size within a factor
  of 2.
- **Freshness guard (reworded 2026-12-07).** A visit is judged only once
  **a scan has been added since arrival**, not on a `/map` stamped after
  arrival. Same test as F50's guard.
- A visit is *unproductive* if the matched cluster shrank by less than 20%.
- Park after two unproductive visits or two navigation failures. Parked
  frontiers stay in the list at `J + 10 m`.
- Reopen when the matched cluster grows by 50% or more.
- When only parked frontiers remain, each gets one look by F47's last
  pass (deferred).
- **Still the first held stage to look at again:** I24 (goals returning to
  the same hard frontier) is what it is for, and has no numbers behind it
  yet.

**D2. Travel-direction continuity.** Experimental; only if replay after B2
still shows straggler returns.

**D3. Viewpoint goals. Replaced by F47.**

### Stage E — not built in pass 1

- **Room-led driving on a partial map.** Rooms are found after pass 1
  (`design-survey.md` §3).
- **A camera judge in goal ordering.**
- **A global depth obstacle layer.** It risks I17. F37 is local-costmap
  only.

## 5. Evaluation

Every comparison uses the same metrics, from A1's report:

- **whether the run finished without operator help, and how it ended;**
- **frontiers left** (`session_end`), and with `look_pass` on, edges
  looked at and seen but not entered;
- time to 95% of final known area, total time, distance;
- goals reached and failed, **with failures from obstacles below the lidar
  counted apart**; jumps; revisits;
- whether any room was missed, checked by eye against the house;
- decision time, median and worst.

Each change is compared on 2 robot runs in the same rooms, with a bag
recorded. Nav2 noise makes single runs misleading.

**Baseline: not settled.** `fri01` (13 goals, 11 reached, `EXPLORED_DONE`,
owner's coverage estimate 85%) is one run, made before the slam change.
Runs `base2` to `base4` (2026-12-08) were made as baselines; `base2` was
spoiled by a parameter edit (`notes.md`, *Exploration control*), and TF41.8
has still to read the others. Depth marks (F37) and the route recheck (I38)
came after all of them, so **B2 needs two fresh runs first.**

## 6. Features

A number is taken when a feature is filed, as the repo rule says.

| Work | Feature |
|---|---|
| A1–A3, C3 | F41 (built; TF41.8, TF41.9 open) |
| A4 | F45 (done) |
| R1, the stall | F46 (done) |
| B1 | F30 (done) |
| Stale-map guard | F50 (not started) |
| Look pass | F47 (deferred) |
| Low obstacles | F37 (done) |
| B2 | F57 (filed 2026-12-18) |
| B3, C1, C2, C4, D1, D2 | not filed |

## 7. Two choices explained

### Why there is a minimum goal distance

- A goal nearer than `xy_goal_tolerance` (0.5 m) is "reached" without the
  robot moving. In `wed03`, 20 of 33 goals went that way; with
  `min_goal_dist_m` 0.6 (TF46.10), none in `thu08`.
- A goal reached without a new scan changes nothing on the map, and the same
  frontier is picked again or the run ends.
- 0.6 m stops the first and not the second. F50 has the choice.

### Why viewpoints are not the default goal

- Frontier cells lie on the known/unknown boundary, so driving to one reveals
  new space. With a 10 m lidar most of a frontier is resolved on the way.
- A viewpoint search costs line-of-sight ray casts per candidate, at every
  decision.
- Where it pays is the edge the normal goal cannot serve. F47 uses it there,
  in a last pass, and optionally on the way (`look_on_the_way_m`). On the
  robot it bought little (F47, *Deferred*).

## 8. Risks

- **The scorer hypothesis may no longer apply.** The replay of `thu11` and
  `fri01` (2026-12-08) says it still does: two jumps, both clearance-caused.
- **Navigation, not goal choice, ended every early run.** Stage R and F37
  answered that. What is left is in the open issues (I42, I45, I40).
- **A smaller goal tolerance may slow every goal.** Measure it before keeping
  it.
- **Denser scans cost the Pi.** The slam change triples the scans slam
  processes. The EKF's stalls (`dome2` I02) are still open; whether this
  adds to them is not known.
- **Replay flatters.** It shows the pick, not what happens after it. Gate on
  robot runs.
- **Path distance treats unknown as impassable.** Borne out: section 2,
  *Where the code breaks "park, never delete" today*.
- **Looks can be wasted.** On replay, looking on the way wasted 7 of 9 stops
  on `f11d`; on the robot, 11 looks took 300 s for about 2 m² (`base2`).
  F47 is deferred for that.

## 9. Decisions (1–6 made 2026-11-30, 7 on 2026-12-02)

1. **Stage order accepted.** A comes before any scorer change, and the
   timeout ceiling (C3) is built alongside A.
2. **F30 is revived for B1 only.** It is not folded into the B2/B3 feature.
3. **No numpy in the pure modules yet.** If pure Python misses the budget,
   try a coarse grid first.
4. **"Done with gaps" goes in telemetry and the result text first.** An
   `ExploreArea` result code (a `dome_nav_msgs` change) only if `dome_mission`
   needs it. **Amended 2026-12-06 by F47** (*Decisions*, user): the outcome
   stays `EXPLORED_DONE`, and an `unentered` list is added to the
   `ExploreArea` result. Telemetry and the result text carry it too.
5. **No arrival images saved for now.**
6. **The timeout is the ceiling in C3,** `30 + L / 0.1` seconds.
7. **Order revised 2026-12-02:** A4, then stage R, then B2. **Revised again
   2026-12-07, proposed:** I33, F47, F37, then B2 after the replay check. The
   rule of decision 1 is kept: measure before changing. **As it went
   (2026-12-18):** the slam settings were done, F47 was tried and deferred,
   F37 was built, and the replay kept B2.

**Pending (owner):** `min_goal_dist_m` up or `xy_goal_tolerance` down
(F50; tuning, not a gate).
