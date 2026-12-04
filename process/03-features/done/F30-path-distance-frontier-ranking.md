# Feature description for feature F30

# F30 — path distance for frontier goals

**Priority**: High

**Date Created:** 2026-07-22

**Done:** yes

**Tasks File Created:** yes

**Tests Written:** yes

**Test Passing:** yes

**History:** deferred 2026-07-29; revived 2026-12-01 as stage B1 of
`process/02-doc/design-pass1-scorer.md` (section 9, decision 2). The July
design sketch is replaced by the one below; the original is in git.

**Description**: The frontier scorer measures how far a candidate is by
**straight-line distance**. That ignores walls. A frontier cell 1 m away on the
far side of a wall looks near, while the real drive is 8 m around or is not
possible at all.

F30 measures distance **along a drivable path on the map** instead, and drops
candidates no path reaches.

**It is opt-in.** A new flag, `use_path_distance`, is off by default. With it
off, goal selection is the same as before F30.

### Why

- A through-wall pick ends in a planner abort, a blacklist entry and another
  pick. Enough of those end the session as `NO_TARGETS_BLOCKED`.
- The goal nudge pulls the goal 0.3 m straight toward the robot. Near a wall
  that can put the goal across the wall from its frontier.
- The timeout ceiling (F41) uses straight-line distance, so a goal around a
  corner gets too little time.
- Stage B2 of the design note (a cost in metres) needs a path length to be
  worth building.

### Scope

- **Path distance field.** One Dijkstra pass per decision from the robot's
  cell, in a new pure module, `path_distance.py`.
  - It passes over free cells whose clearance is at least `robot_radius`.
  - Unknown and occupied cells are impassable.
  - Straight steps cost one cell, diagonal steps √2 cells.
  - It keeps each cell's parent, so the path to any reached cell can be read
    back.
- **Robot cell not passable.** Start from the nearest passable cell within
  0.3 m. If there is none, use straight-line distance for that decision.
- **Scoring.** With the flag on, each candidate's distance is its path length,
  and candidates the pass does not reach are dropped. The scorers and their
  weights do not change.
- **Path nudge.** With the flag on, the goal is the path cell 0.3 m
  (`goal_inset_m`) back from the frontier cell, not a point on the straight
  line to the robot.
- **Blocked report.** When every candidate is dropped as unreached, the
  session's diagnostics say how many.
- **Timeout ceiling.** The node uses the goal's path length for
  `30 + L / 0.1` when the algorithm supplies one.
- **Decision record and replay.** The record stores the path length of the
  goal and of each candidate. Replay gains two scorers:
  - the live scorer with path distance on, to test F30 on recorded maps;
  - the live scorer with the clearance *preference* off and the clearance
    *floor* kept. Today's `no_clearance` drops both, which blurs TF41.8.
- **Compute budget.** A decision takes under 0.5 s on the Pi for a 12 × 12 m
  map at 0.05 m. If pure Python misses it, run the pass on a 0.1 m grid
  (design note, decision 3). No numpy.
- **Spec:** *Exploration* describes the flag; F30 leaves the non-goals list.

### Out of scope

- The metre cost and the pocket filter (B2, B3).
- Retiring `preferred_goal_distance`. With path distance on it means metres
  of path, and may need retuning.
- Ranked candidate lists and goal hooks (C1, C2).
- Turning the flag on by default. That waits for the robot run.

## How to Demo

**Setup**: the two recorded decision files from 2026-11-30 (`f41demo1`,
`f41demo3`) for step 1. The sim stack for steps 2–4, in the `multi_room`
world.

**Steps**:

1. `python3 tools/explore_replay.py ~/.dome/telemetry/explore-2026-11-30-f41demo3.decisions.jsonl`
2. Run one sim exploration session with `use_path_distance` off
   (`--map_name f30off`).
3. Run one with it on (`--map_name f30on`).
4. `python3 tools/explore_report.py` on both telemetry files.

**Expected output**:

1. The summary has a `path_distance` row and a `no_clearance_bonus` row, each
   with a count of changed picks and the mean change in distance. The live
   scorer still reproduces every recorded pick.
2. A baseline run, unchanged from before F30.
3. No goal is sent to a frontier across a wall from the robot. Each
   `goal_sent` row carries a path length that is at least its straight-line
   distance.
4. The run with the flag on has fewer aborted goals and a smaller final
   blacklist than the run with it off.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
