# F47 — Drive up and look at openings the explorer can't enter

**Priority**: High

**Date Created:** 2026-12-06

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Deferred 2026-12-08**, by the user: too much time for what it gives.

- **On the robot the looks bought almost nothing.** Run `base2`: 11 looks
  took 300 s and 37 m of driving for about 2 m² more map than a baseline, and
  two baselines differ from each other by 4 m² (`TF47-results.md`, TF47.8).
- **The robot stands still 5 to 10 s before each look.** The pick takes 2 to
  3 s; the rest is unexplained.
- **A look stops 0.5 m short** (`xy_goal_tolerance`), too far to see into a
  narrow opening.
- **What exists:** TF47.0–TF47.3 and TF47.7 are done and in the code, with no
  tests. `look_pass` now defaults to **off**; set it true to bring the pass
  back.
- **What is left:** TF47.4–TF47.6, the other half of TF47.8, and TF47.9
  (tests) and TF47.10.
- **Worth keeping:** the list of openings seen but not entered. A map of
  rooms and doors needs it, and the builder can take it from the finished map
  without driving up to anything.

**Description**: Implements I32. Today a frontier edge whose goal is too
near a wall, or that no path reaches, is *settled*: the run ends
`EXPLORED_DONE` beside it, without ever taking a closer look. This feature
adds a **last pass**: before ending, send the robot to a safe place near each
such edge, where its lidar can see into the opening. If the new scan shows a
way in, normal exploration carries on through it.

## Why

- **f11b (2026-12-04, I32):** most missed openings had a safe place to look
  from. One the user drove through by hand was passable, and had more space
  behind it.
- **f11d (2026-12-06):** the run ended next to an opening the user clicked at
  (3.27, 0.74). Its 21-cell edge had 7 reachable cells, all refused because
  their goals had 0.18–0.23 m of clearance (the floor is 0.37 m); 14 cells had
  no path.
- **A goal is always a place to pass through, never a place to look from.**
  The look is worth it even if the robot can never fit: the lidar sees through
  the gap and maps the walls beyond it. The aim of exploring is the map.

## Scope

1. **Look points.** For each edge of at least **5 cells** refused as
   *settled* (clearance floor, no path, and also edges under
   `min_frontier_size`), find a look point:
   - reachable by the explorer's path field;
   - at least the clearance floor (`robot_radius + clearance_margin_m`,
     0.37 m today) from any wall;
   - with a clear straight line through known free cells to at least half of
     the edge's cells;
   - at most 3 m from the edge;
   - the nearest such point to the edge wins.
   - The lidar sees all round, so the goal's heading doesn't matter.
   - **Agreed with the user on the f11b and f11d maps** (TF47.0,
     2026-12-06; `process/04-tasks/results/TF47-results.md`).
2. **Last pass.** Once no normal goal is left. Visit look points
   nearest-first. A look also counts for every other edge it sees at least
   half of. After each look, run normal selection again: a new scan may have
   opened a way in.
   - **Capped:** at most `look_max_count` looks (15) or `look_max_s` seconds
     (300) per session, whichever comes first.
3. **Look on the way (optional).** With `look_on_the_way_m` > 0, a settled
   edge whose look point is within that path distance is looked at before
   the next normal goal. **Off by default (0)**: on the replayed runs it
   halved f11b's last pass but wasted 7 of 9 stops on f11d. The robot run
   (TF47.8) compares 0 and 1 m before a default is chosen.
4. **Look once per edge.** Mark an edge inspected after its look. Look again
   only if the map near it has changed enough to give a new view.
5. **Record what can't be entered.** If after the look there is space beyond
   the gap but still no way in, keep it as *seen but not entered*: where it
   is, where the entrance is, how wide the gap measured. The run ends
   "explored, plus these places seen but not entered".
6. **Safety limits unchanged.** The 0.37 m floor and `robot_radius` stay as
   they are; only where the robot stops changes.

## Out of scope

- **F32's candidate-source abstraction is not required.** Look points are a
  second goal source inside the frontier algorithm, not a pluggable source.
  (F32 was deleted on 2026-12-08, never started.)
- Lowering `clearance_margin_m` (considered on 2026-12-06, dropped: point 6).
- Driving through a gap narrower than the path rule allows.

## Spec change

`process/02-doc/spec.md` (*Ending*) says that once every edge left is settled,
the run ends `EXPLORED_DONE`. With this feature, the run ends only once every
such edge has also been looked at, or has no look point. TF47.1 amends it.

## Decisions (user, 2026-12-06)

- **The result:** outcome stays `EXPLORED_DONE`, plus a new list,
  `unentered`, in the `ExploreArea` result. This changes `dome_nav_msgs`, so
  `dome_mission` (the caller) must be rebuilt.
- **The list is kept for the session only**, not with the saved map.
- **`look_pass` is on by default.** (Changed to off when the feature was
  deferred, 2026-12-08.)

## How to Demo

**Setup**: robot and VM split run (`explore.launch.py --explorer False` on the
Pi, `station.launch.py --explorer True` on the VM), with a **new** map name,
in the area of runs f11b and f11d. Wait about a minute after the Pi launch
before sending the goal.

**Steps**:
1. Send the explore goal and let the run reach its last pass. Do it twice:
   `look_on_the_way_m` 0, then 1.0, and compare total time and known area.
2. Watch the page: the robot should stop near the opening at (3.27, 0.74)
   (f11d's frame) and the openings of I32, then carry on or move on.
3. Read the run's `explore-*.jsonl`: `look_sent`, `look_result` and the
   final list of places seen but not entered.

**Expected output**: the run does not end next to an opening it never looked
into. Known area at the end is greater than f11d's 48.5 m² in the same
space, or the openings left are listed as seen but not entered, with their
gap widths.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
