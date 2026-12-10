# TF53 Validate the real robot in a new place: the second floor (F53)

> **Renumbered 2026-12-10: this was F52.** The VM filed its own F52 (*faster on
> long goals*) the same week and pushed first, so this one, still unpushed on
> the robot, became F53. `TF52.N` in earlier notes about the second floor means
> `TF53.N` here.

**Date Created:** 2026-12-09

Results go in `process/04-tasks/results/TF53-results.md`, under each step's
heading.

**Trimmed 2026-12-09** to one explore run (`up1`). The teleop map, the hand
sketch, run 2, the resume test and the rooms-and-doors scoring were dropped,
and the steps renumbered.

**On tests:** every step but the last is a run on hardware or a reading of
its output, so no automated test is feasible for it; each step says what is
checked by hand instead. Tests come with the fixes, in TF53.5.

## Status

| Step | Title | Status |
|---|---|---|
| TF53.0 | Agree the criteria and the open questions | done (2026-12-09) |
| TF53.1 | Prepare the floor | stairs blocked (2026-12-09); open doors not yet noted |
| TF53.2 | Preflight | robot side and discovery done (2026-12-09); reach not done |
| TF53.3 | Explore run (`up1`) | not done |
| TF53.4 | Read the run | not done |
| TF53.5 | Findings: issues, and tests for any fix | not done |

## TF53.0 — Agree the criteria and the open questions

**Description**: The user settles F53's *What counts as passing* and its open
questions. The feature file is edited to match.

**Check**: no open question is left in the feature file.

## TF53.1 — Prepare the floor

**Description**: Done by the user, on the floor.

- **Block the top of the stairs** with something solid and taller than
  0.2 m. Nothing else in the stack stops the robot at a drop.
- Clear or note low obstacles: rug edges, thresholds, cables, shoes.
- Leave the doors as they are; note which were open.

**Check**: the stairs are blocked before the robot moves on its own; the
open doors are noted in the results file.

## TF53.2 — Preflight

**Description**:

- Robot and VM on the current commit and rebuilt; the VM's hand edit
  `"look_pass": False` dropped.
- The installed copy is current (`colcon build --packages-select dome_nav`).
- No stale nodes (`ps`, not `pkill -f`).
- `base.launch.py` running; battery level read and recorded.
- **No address is assumed.** Every address is read on the day
  (`hostname -I` on each machine) and written in the results file.
- **The VM can talk ROS to the robot:** same subnet (bridged adapter, no
  second adapter), and the same `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION` and
  `ROS_AUTOMATIC_DISCOVERY_RANGE` as the robot.
- From the room farthest from the access point:
  `ros2 node list --no-daemon --spin-time 10` on the VM lists the robot's
  nodes, and `ros2 topic hz /scan` there shows a steady rate (I19).
- **If the VM cannot be made to see the robot,** the session runs all on
  the robot and the results file says so.
- `up1` does not exist in `~/.dome/slam_maps/`, nor `up1` in `~/bags`.

**Check**: each line above has a recorded yes, or a reason the session
stopped.

## TF53.3 — Explore run (`up1`)

**Description**: A fresh map, robot + VM. Record a bag (`notes.md`, the
`ros2 bag record` line under *Exploration control*) as `~/bags/up1`. Send
the `ExploreArea` goal. **The operator follows the robot with the pad** and
stops it only for safety. Each stop, nudge or rescue is written down with
the time and place.

**Check**: the run ends by itself with an outcome; the four map files, the
telemetry file, the snapshots file and the bag exist.

## TF53.4 — Read the run

**Description**: `python3 tools/explore_report.py` on the run's telemetry,
the map picture, and `python3 tools/build_rooms.py up1`. Record:

- the outcome, and whether it matches what happened;
- duration, goals sent, reached, failed and why;
- which reachable rooms were mapped and which were not, and for each one
  missed, the reason read from the telemetry (`rejected`, `no_frontier`,
  the snapshots);
- each operator intervention against the telemetry at that time;
- Pi CPU and any `EKF` or action-ACK errors in the log;
- what `up1.rooms.png` shows, without scoring it.

**Check**: every reachable room is marked *mapped*, or *missed* with a
reason.

## TF53.5 — Findings: issues, and tests for any fix

**Description**:

- Fill in an answer for each passing criterion in the results file.
- File an issue for each fault. A fault that matches an open issue (I16,
  I17, I19, I22, I24, I31, F50) is added to that issue instead.
- Record the new map and bag names in `current.md`.
- Propose rank-file changes to the user; do not make them.
- **Tests:** F53 itself has no code, so it has no test suite. A fault fixed
  under F53's session gets its regression test with the fix; a fault left
  as an issue gets its test when that issue is fixed. If nothing is fixed,
  record "no code, no tests" and set the feature's two test fields to
  `n/a`.

**Check**: `python3 -m pytest test/` passes; every fault in the results file
names its issue.
