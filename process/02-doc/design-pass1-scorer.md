# Design: fixing the pass 1 frontier scorer, in measured stages

**Version:** 3

**Last edited:** 2026-12-07

Date: 2026-11-27. **Rewritten 2026-12-07** as current state plus plan, after
stage R's gate passed and F47 and I33 were filed.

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
| R | Finish a run | **Gate passed 2026-12-04** on `thu08` and `thu11` (F46, closed) |
| B1 | Path distance, path nudge | Built, **on by default** (F30, closed) |
| — | Don't end on a stale map | **Next.** I33; section 4 |
| — | Look at openings the robot can't enter | **In progress.** F47: TF47.0–TF47.2 done, TF47.3 next; replaces D3 |
| R3 | Obstacles below the lidar | F37, deferred; **the cause of every abort in `thu11` and `fri01`** |
| B2 | Cost in metres | Not filed. A replay check comes first (section 4) |
| B3, C1 (rest), C2, C4, D1, D2 | Pocket filter, ranked list, hooks, heading, parking | On hold |

**Order of work now: I33, F47, F37, then B2.** The rank file
(`~/ros2_ws/src/dome2/stack/backlog-rank.md`) is the authority on order; this
line is the reasoning behind it.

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
- **F47 is the cure:** look at each such edge from a safe place, and report
  the ones still not entered.
- **F47 must also report the edges it never looked at** (cap reached, no
  look point, under 5 cells), or the rule is still broken for those
  (`design-survey.md` §2, *What "done" means*).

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
  the clearance column can do. Whether `thu11` and `fri01` still jump is
  **[unverified]**.

## 4. The plan

### Don't end on a stale map (I33) — next

**The problem.** A goal can count as reached after a move too short for slam
to add a scan. The map is unchanged, it offers no new goal, and the run ends.

- `min_goal_dist_m` is 0.6 m and Nav2's `xy_goal_tolerance` is 0.5 m
  (`nav2_params_explore_real.yaml`), so a goal guarantees only **0.1 m** of
  travel.
- slam adds a scan about every **0.27 m** of travel since 2026-12-04
  (`minimum_travel_distance` 0.3, `minimum_travel_heading` 0.0; it was about
  0.9 m). A turn on the spot adds nothing.
- So the config change narrows the gap and does not close it.

**Two parts, both wanted:**

1. **The guard (I33 item 3).** "No goals left" ends the run only if a scan
   has been added since the robot last moved. Otherwise the robot makes a
   short move first. **A fresh `/map` stamp is not the test:** on `f11b` the
   map was published while frozen. How the node learns that a scan was added
   is **[unverified]**; the pose graph is one source.
2. **Make a reached goal usually mean a real move.** Either raise
   `min_goal_dist_m` to about 0.8 m (tolerance 0.5 + 0.27), or lower
   `xy_goal_tolerance`.
   - **Neither closes the gap; only the guard does.** The 0.27 m is counted
     from the last scan that passed slam's first check, not from where the
     goal started (I33, *Cause*). A robot that moves 0.3 m back towards
     that point adds no scan. This part only makes a stale ending rarer.
   - **So the choice is a tuning matter (owner), not a gate.** Raising the
     minimum is the smaller change but refuses more near goals. Lowering
     the tolerance also cures the bad parking of TF46 (reached 0.24 m short
     of a goal, 0.20 m from a wall) but may slow every goal on a loaded Pi;
     measure before keeping it.

**Has the config change run on the robot?** Probably, and the notes don't
say so. The change was committed on 2026-12-04 (`f0cfe78`) and is in the
installed config; maps `f11c`–`f11f` on the robot are dated 2026-12-06.
**[unverified]** that those runs used it, and whether the map kept up, the
Pi's CPU held and the EKF stayed quiet. `f11c` is taken as a map name.
Confirm from those runs' telemetry before making another.

### F47 — look at openings the robot can't enter — next

- Feature file: `process/03-features/notdone/F47-look-at-narrow-openings.md`.
- **It replaces D3** (viewpoint goals): a reachable point, at least the
  clearance floor from walls, with line of sight to half the edge's cells,
  at most 3 m away. D3 had 1.5 m and applied only to parked frontiers.
- **It delivers D1's report:** the run ends "explored, plus these places seen
  but not entered".
- **It depends on I33's guard, not only on the config change.**
  - A look is a Nav2 goal with a 0.5 m tolerance, and slam wants 0.27 m of
    travel. A look point within 0.5 m of the robot is "reached" without a
    move, adds no scan, and the edge would be marked looked at for good.
  - The look point is the one nearest the edge and the pass goes
    nearest-first, so short looks are the likely case, not the rare one.
  - **So an edge counts as looked at only once a scan has been added since
    arrival** (the test of *Don't end on a stale map*, part 1). This is a
    precondition of TF47.4. Not yet in F47's task file. **[unverified]**
    that `look_pass.py` has no such check; a grep found no mention of a
    minimum distance or the tolerance.

### R3 — obstacles below the lidar (F37)

Outside this note, and now the largest remaining cause of failed goals. Until
F37 exists, runs are made with the floor cleared.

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
  F47's 5-cell minimum is its own guard; revisit B3 if looks are wasted on
  pockets.

**Stage B gate (restated 2026-12-07).** The earlier gate asked for failed
goals to halve; the failures now come from obstacles below the lidar, which
no scorer changes.

- In replay, B2 removes most jump flags.
- On the robot, 2 runs in the rooms of the baseline (section 5): **no more
  jumps than the baseline, total time and distance no worse, the same rooms
  found, and the run still ends on its own.**
- **The baseline's jump count is not known yet.** The replay above supplies
  it; the gate has no number until then.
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
  arrival. Same test as the I33 guard.
- A visit is *unproductive* if the matched cluster shrank by less than 20%.
- Park after two unproductive visits or two navigation failures. Parked
  frontiers stay in the list at `J + 10 m`.
- Reopen when the matched cluster grows by 50% or more.
- When only parked frontiers remain, each gets one look by **F47's last
  pass**.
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
- **A global depth obstacle layer.** It risks I17. F37 stays local-costmap
  only.

## 5. Evaluation

Every comparison uses the same metrics, from A1's report:

- **whether the run finished without operator help, and how it ended;**
- **edges left settled, looked at, and seen but not entered** (with F47);
- time to 95% of final known area, total time, distance;
- goals reached and failed, **with failures from obstacles below the lidar
  counted apart**; jumps; revisits;
- whether any room was missed, checked by eye against the house;
- decision time, median and worst.

Each change is compared on 2 robot runs in the same rooms, with the floor
cleared and a bag recorded. Nav2 noise makes single runs misleading.

**Baseline: to be taken again.** `fri01` (13 goals, 11 reached,
`EXPLORED_DONE`, owner's coverage estimate 85%) is one run, made before the
slam change of I33. Comparing F47 or B2 against it would mix in that change,
and breaks the two-run rule above. **Two runs after I33 is confirmed, before
F47's robot run (TF47.8), are the baseline.** Until then `fri01` is a rough
guide only.

## 6. Features

A number is taken when a feature is filed, as the repo rule says.

| Work | Feature |
|---|---|
| A1–A3, C3 | F41 (built; TF41.8, TF41.9 open) |
| A4 | F45 (done) |
| R1, the stall | F46 (done) |
| B1 | F30 (done) |
| Stale-map guard | I33; no feature yet |
| Look pass | F47 (in progress; TF47.3 next) |
| Low obstacles | F37 (deferred) |
| B2 | not filed |
| B3, C1, C2, C4, D1, D2 | not filed |

## 7. Two choices explained

### Why there is a minimum goal distance

- A goal nearer than `xy_goal_tolerance` (0.5 m) is "reached" without the
  robot moving. In `wed03`, 20 of 33 goals went that way; with
  `min_goal_dist_m` 0.6 (TF46.10), none in `thu08`.
- A goal reached without a new scan changes nothing on the map, and the same
  frontier is picked again or the run ends.
- 0.6 m stops the first and not the second. Section 4, *Don't end on a stale
  map*, has the choice.

### Why viewpoints are not the default goal

- Frontier cells lie on the known/unknown boundary, so driving to one reveals
  new space. With a 10 m lidar most of a frontier is resolved on the way.
- A viewpoint search costs line-of-sight ray casts per candidate, at every
  decision.
- Where it pays is the edge the normal goal cannot serve. F47 uses it there,
  in a last pass, and optionally on the way (`look_on_the_way_m`).

## 8. Risks

- **The scorer hypothesis may no longer apply.** The replay of `thu11` and
  `fri01` finds out before B2 is built.
- **Navigation, not goal choice, ended every early run.** Stage R answered
  that. What is left of it is F37.
- **A smaller goal tolerance may slow every goal.** Measure it before keeping
  it.
- **Denser scans cost the Pi.** The I33 change triples the scans slam
  processes. Watch the CPU and the EKF's "Failed to meet update rate"
  messages (`dome2` I02) on run `f11c`.
- **Replay flatters.** It shows the pick, not what happens after it. Gate on
  robot runs.
- **Path distance treats unknown as impassable.** Borne out: section 2,
  *Where the code breaks "park, never delete" today*.
- **Looks can be wasted.** On replay, looking on the way wasted 7 of 9 stops
  on `f11d`. F47 caps the pass (15 looks, 300 s).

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
   rule of decision 1 is kept: measure before changing.

**Pending (owner):** `min_goal_dist_m` up or `xy_goal_tolerance` down
(section 4; tuning, not a gate).
