# F45 — Record why a run ends (scorer stage A4)

**Priority**: High

**Date Created:** 2026-12-02

**Done:** yes

**Tasks File Created:** yes

**Tests Written:** yes

**Test Passing:** yes (456 passed; robot run `f45run1`)

**Description**: Stage A4 of `process/02-doc/design-pass1-scorer.md`. Four
robot runs have ended early and the record cannot say why: a blocked ending
does not list the goals the node rejected, the costmap is never saved, and
a stalled goal leaves no trace of what the robot was asked to do. This
feature records those things. **It changes nothing about how the robot
explores**, apart from one bug fix (I29).

It is stages 2 and 4 of the telemetry design
(`dome_telemetry/process/02-doc/design-telemetry.md`), built ahead of that
design's shared library because stage R of the scorer plan waits on it.

## What changes

### Rejected candidates in telemetry

- `goal_sent` and `no_frontier` rows gain a `rejected` list: each candidate
  the node dropped before sending a goal, with its position, the reason
  (`lethal` or `outside_costmap`) and the costmap cost.
- An empty list is written as empty, so "nothing was rejected" can be told
  from "not recorded".

### Snapshots of what the node saw

- **A new sidecar file,** `<telemetry stem>.snapshots.jsonl`, beside the
  decisions file. It is separate so that `explore_replay.py`, which treats
  every decisions row as a pick, is unaffected.
- **Each snapshot holds** the map and the global costmap (compressed, as the
  decisions file stores the map), the robot position, the blacklist, the
  rejected list and what triggered it.
- **When one is written** is set by a new explorer parameter,
  `costmap_snapshots`:
  - `failures` (default): on a goal that was not reached, and on the first
    and last tick of a streak with no usable frontier;
  - `all`: also at every goal sent;
  - `off`: never.
- The parameter is a ROS parameter for now. It moves to the telemetry YAML
  when that exists (telemetry design, stage 3).

### Two fixes

- **One `session_end` per session, and no tick after it** (I29). Run
  `f41full3-3` wrote three and ticked twice more. This also stops the three
  map-save requests F44 now makes.
- **The telemetry file is opened on its first row,** so an aborted launch
  leaves no empty file.

## Out of scope

- Any change to goal selection or to the rejection rules: that is stage R.
- The local costmap and velocity commands: one bag run covers those
  (TF45.8).
- Reading the new records in `domelog`: that belongs to F43.

## How to Demo

**Setup**: the robot stack, `bl dome2 robot.launch.py --options "d sl n e"
--map_name f45demo`, with the exploration-failure bag recording
(`notes.md`, *Exploration control*, plus `/global_costmap/costmap`).

**Steps**:
1. Send an `ExploreArea` goal and let the session end.
2. `grep -c session_end ~/.dome/telemetry/explore-<date>-f45demo.jsonl`
3. Look at the `rejected` field of the `goal_sent` and `no_frontier` rows.
4. `wc -l ~/.dome/telemetry/explore-<date>-f45demo.snapshots.jsonl`
5. Check the time of `~/.dome/slam_maps/f45demo.posegraph` (F44's TF44.6).

**Expected output**:
1. The run ends as before.
2. `1`.
3. Every such row has a `rejected` list; a blocked ending shows whether
   candidates were rejected and why.
4. One line per failed goal, plus two per no-frontier streak.
5. The file time is the session's end, not the launch.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
