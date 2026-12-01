# Feature description for feature F41

# F41 — measure exploration; goal timeout as a ceiling

**Priority**: High

**Date Created:** 2026-11-30

**Done:** no

**Tasks File Created:** yes

**Tests Written:** yes

**Test Passing:** no

**Description**: Stage A of `process/02-doc/design-pass1-scorer.md`, plus its
C3, as decided in that note's section 9. It makes exploration runs
*measurable* and removes the main cause of failed goals seen on 2026-11-24
(8 of 17 goals hit the fixed 25 s timeout).

**The scorer does not change.** Which goal is picked is the same before and
after F41.

### Why

- The 11-24 run had 4 goals reached, at about 0.05–0.15 m/s. A fixed 25 s
  cannot cover a goal much over 2 m at that speed.
- The node already abandons a goal after 20 s without progress
  (`check_stuck`). So the 25 s timeout mostly kills goals that are still
  moving.
- There is no tool to read a telemetry file, and no record of *why* a goal was
  picked. The scorer hypothesis (the design note's section 3) cannot be
  tested without one.

### Scope

- **`robot_xy` on timeouts.** `goal_result.robot_xy` is `null` on every
  timeout because `check_goal_timeout` passes `None`. Fix it.
- **Timeout ceiling (C3).** `timeout = 30 + L / 0.1` seconds, where `L` is the
  straight-line distance to the goal when it is sent. Path length replaces it
  when F30 is revived. The stuck detector is unchanged.
- **Goal report (A1).** `tools/explore_report.py` reads an
  `explore-*.jsonl` telemetry file and prints one row per goal and a session
  summary.
  - Per goal: distance, status, elapsed time, robot position, speed.
  - **Revisit** flag: within 1 m of an earlier goal, two or more goals back.
  - **Jump** flag: over 4 m from the previous goal while a frontier within
    2 m was available. It needs a decision record, so it is blank for runs
    recorded before F41.
- **Decision record (A2).** At each `goal_sent` the node writes the map
  (zlib-compressed grid plus `MapInfo`), the robot pose, the blacklist, the
  tuning, and the top 5 candidates with each score component. One file per
  session, next to the telemetry file.
- **Replay (A2, A3).** `tools/explore_replay.py` re-runs a scorer on each
  recorded decision and reports how often the pick changes and how much
  nearer it is. Three scorers:
  - the live one (must reproduce the recorded pick);
  - the live one with `w_clearance` 0;
  - the design note's B2 metre cost, with straight-line distance for `L`.
- **Layout:** the logic is in ROS-free modules in the package, in the style of
  F39. The two files under `tools/` are thin command-line wrappers.
- **Spec:** *Exploration* gains the timeout rule and the decision record.

### Out of scope

- Any change to goal selection (stages B and D).
- Ranked candidates, goal hooks and goal heading (C1, C2, C4).
- Path distance (F30).
- Lowering the Pi's load.

## How to Demo

**Setup**: the robot's 11-24 telemetry file,
`~/.dome/telemetry/explore-2026-11-24-f38demo.jsonl`. For steps 2–4, a sim or
robot exploration run made after F41 is built.

**Steps**:

1. `python3 tools/explore_report.py ~/.dome/telemetry/explore-2026-11-24-f38demo.jsonl`
2. Run one exploration session (`--map_name f41demo`), in sim or on the robot.
3. `python3 tools/explore_report.py ~/.dome/telemetry/explore-<date>-f41demo.jsonl`
4. `python3 tools/explore_replay.py ~/.dome/telemetry/explore-<date>-f41demo.decisions.jsonl`

**Expected output**:

1. 17 goal rows: 4 reached, 8 timeout, 2 aborted, 3 stuck. Jump column
   blank. Speeds of the reached goals about 0.05–0.15 m/s.
2. A `.decisions.jsonl` file appears beside the telemetry file. A goal that
   is still making progress after 25 s is not abandoned. Timed-out goals, if
   any, have a `robot_xy`.
3. The report now fills the jump column.
4. The live scorer reproduces every recorded pick. The other two scorers show
   a count of changed picks and the mean change in distance.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
