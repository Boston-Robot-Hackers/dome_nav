# F43 — `domelog` plug-in: report, filters, replay

> **Deferred 2026-12-08 (user), never started.** It waits on `dome_telemetry`
> F04 (`domelog`), which is not approved either. Only TF43.3, the plug-in
> module, needs F04; the `report` columns and `filters` work standalone
> through `tools/explore_report.py` and could be revived on their own.

**Priority**: Low

**Date Created:** 2026-12-02

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: The exploration commands of the stack-wide telemetry
analyzer `domelog` (`dome_telemetry` F04). They turn the hand analysis done after run
`f41full3-3` into three commands that work offline on a run's telemetry and
decisions files. Design: `dome_telemetry/process/02-doc/design-telemetry.md`, stage 1.

No change to what the explorer writes.

## What changes

### `report`: more columns in the per-goal table

Added to what `tools/explore_report.py` prints today:

- **`sent`:** the time the goal was sent.
- **`moved_m`:** straight-line distance the robot moved between send and
  result.
- **`start_clr` and `goal_clr`:** distance from the robot's start and from
  the goal to the nearest occupied cell, from the map recorded at the pick.
- **Flags:** `barely moved`, `never moved`, `start<floor`, `goal<floor`,
  beside the existing `jump` and `revisit`.
- **Header:** the clearance floor in use, and the number of `session_end`
  rows when it is not one.

### `filters`: why were clusters rejected

New. For one recorded pick (`--goal N`, default the last), a row per large
cluster: how many of its cells the blacklist, the distance range and the
clearance floor each removed, how many were kept, and its best clearance.
Then a note when `no_frontier` ticks follow although cells were kept.

### `replay`

Today's `tools/explore_replay.py`, unchanged, offered as a plug-in command.

### The plug-in

- **`dome_nav/domelog_plugin.py`** lists the three commands for `domelog`:
  name, help line, and a function from the run's file paths and options to
  text.
- **It imports nothing from `dome_telemetry`.** `dome_nav` gains no dependency.
- **`tools/explore_report.py` and `tools/explore_replay.py` keep working**
  as entry points over the same functions.

## Limits to state in the output

- **Clearances come from the SLAM map, not a costmap.** The costmap is not
  recorded until stage 4.
- **`filters` replays the map at the pick,** which may be older than the
  tick being explained.

## How to Demo

**Setup**: `~/.dome/telemetry/explore-2026-12-02-f41full3-3.jsonl` and its
`.decisions.jsonl`. Steps 1 and 2 need `dome_telemetry` F04; step 3 does not.

**Steps**:
1. `python3 ~/ros2_ws/src/dome_telemetry/tools/domelog.py report explore-2026-12-02-f41full3-3`
2. `python3 ~/ros2_ws/src/dome_telemetry/tools/domelog.py filters explore-2026-12-02-f41full3-3 --goal 11`
3. `python3 tools/explore_report.py ~/.dome/telemetry/explore-2026-12-02-f41full3-3.jsonl`

**Expected output**:
1. Prototype A in TF43.0: 11 goals; goal 4 flagged `barely moved`; goal 11
   flagged `never moved; start<floor; goal<floor` with `start_clr` 0.20;
   header shows three `session_end` rows.
2. Prototype C in TF43.0: 84 clusters, 17 large, 70 cells kept in 7
   clusters, and the note that 30 `no_frontier` ticks follow.
3. The same table as step 1, without the battery summary.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
