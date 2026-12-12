# Feature description for feature F53

> **Renumbered 2026-12-10: this was F52.** The VM filed its own F52 (*faster on
> long goals*) the same week and pushed first, so this one, still unpushed on
> the robot, became F53. `TF52.N` in earlier notes about the second floor means
> `TF53.N` here.

# F53 — validate the real robot in a new place: the second floor

**Priority**: High

**Date Created:** 2026-12-09

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: Run one autonomous exploration on the real robot in a place
it has never mapped: the second floor of the house, which has many rooms.
Record what works and what does not. **F53 adds no behaviour.** Its product
is a results file, a saved map and a bag, and an issue for each fault found.

**Trimmed 2026-12-09** to a single explore run, before anything fancier.
The teleop reference map, the hand sketch, a second run, a resume test and
scoring rooms and doors against a sketch were dropped (see *Not in scope*).

### Why

- Every real map so far was made on one floor. The settings (slam, the
  frontier scorer) were tuned there. Nobody knows whether they hold
  elsewhere.
- The spec's first goal is to "build a map of an unknown indoor space with no
  teleop". That has never been checked on a space that was actually unknown.

### Scope

- **`explore` mode:** one autonomous run on the fresh map name `up1`,
  recorded in a bag (`~/bags/up1`).
- **Map persistence:** the run leaves all four map files.
- **A look at rooms:** `build_rooms.py up1` is run afterwards and its picture
  kept. It is looked at, not scored.

### Not in scope

- **A teleop reference map, a hand sketch of the floor, a second run, a
  resume test, and scoring rooms and doors against a sketch.** Dropped
  2026-12-09; a later feature if wanted.
- **`nav` mode.** The real-robot Nav2 params are not migrated (F36 TF36.3).
- **Fixes.** A fault found here becomes an issue, with its own test when it
  is fixed. Config changes during the session are recorded, not kept
  silently.
- **Depth, objects, F51's obstacle work.** The depth recording (F51 TF51.1)
  does not share this session (decided 2026-12-09).

### Hazards of this place

- **The stairs.** The lidar sees one slice about 0.175 m above the floor
  (`notes.md`, *Hazard: obstacles below the lidar plane*). A stairwell going
  down is open floor to it, and nothing in the stack sees a drop. **The top
  of the stairs must be physically blocked** with something the lidar sees
  (taller than 0.2 m, solid) before the robot moves on its own.
- **Low obstacles** (rugs' edges, thresholds, cables, shoes) are invisible
  for the same reason. Clear them or note them.
- **Wi-Fi.** Whether the robot reaches the VM from every room upstairs is
  unverified (I19).
- **A new laptop and a new VM instance.** Nothing about the network is
  assumed: addresses are read on the day, and the preflight checks that the
  new VM sees the robot before the run depends on it.

### What counts as passing

Agreed 2026-12-09.

- The run ends with a truthful outcome, and the reason it ended can be read
  from its telemetry.
- The run maps the rooms the robot could reach, judged by eye against the
  floor, with no help from the operator.
- No collision, no wedge, and no approach to the blocked stairs that the
  operator had to stop.
- All four map files exist after the run.

A failed criterion does not fail the feature. **F53 is done when each
criterion has a recorded answer and each fault has an issue.**

### Decisions (2026-12-09)

- **Placement:** robot + VM, the explorer on the VM.
- **Map name:** `up1`.
- **Doors:** left as they are on the day; not recorded in advance.
- **Depth recording:** not in this session.

## How to Demo

**Setup**: robot on the second floor, stairs blocked, `dome2`'s
`base.launch.py` running, battery charged.

**Steps**:
1. Robot: `bl dome2 explore.launch.py --map_name up1 --explorer False`
2. VM: `bl dome2 station.launch.py --explorer True --map_name up1`
3. `ros2 action send_goal --feedback /explore_area dome_nav_msgs/action/ExploreArea "{map_name: ''}"`
4. When it ends: `python3 tools/explore_report.py ~/.dome/telemetry/explore-<date>-up1.jsonl`
5. `python3 tools/build_rooms.py up1`

**Expected output**: the run ends with an outcome that matches what
happened; `up1.pgm` shows the rooms the robot could reach;
`TF53-results.md` has an answer for each passing criterion.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
