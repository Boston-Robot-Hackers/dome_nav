# F48 — Map builder: rooms and doors from a finished map

**Priority**: High

**Date Created:** 2026-12-08

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: The first piece of the *hierarchical map*
(`process/02-doc/design-survey.md`, layer 3). Given a saved map, find its
doors and rooms and write them to a file beside the map, with a picture.

It runs offline, on a finished map. It adds no node and no ROS interface
(spec, *Map products*).

## The rule

- **A door** is a narrow place whose wall-to-wall cut splits the free floor
  into two parts of at least 4 m² each.
- **A room** is a part of the free floor left when every door is cut.
- **A gap between furniture is not a door**, because the floor stays joined
  round the furniture. This is what the first probe got wrong: it took any
  narrow place that widens on both sides, and gave four different answers on
  four maps of one floor.

## What the probe showed (2026-12-08)

Scratch code: `scratchpad/room_probe/rooms_cut.py`. Seven saved maps of the
same floor; the user confirmed the split is the real one.

| Map | Door width | Rooms |
|---|---|---|
| `fri01` | 1.14 m | 23.7, 18.1 m² |
| `base2` | 1.45 m | 23.8, 21.0 m² |
| `base3` | 1.12 m | 22.5, 21.5 m² |
| `base4` | 1.10 m | 22.6, 19.3 m² |
| `thu08` | 1.06 m | 22.8, 18.7 m² |
| `thu11` | 1.10 m | 22.8, 18.3 m² |
| `base1` | none found | 45.6 m², one room |

Wider limits (cut up to 2.2 m, neck up to 2 m) found the same doors.

## Open questions

- **A passage has two ends.** The neck on this floor is a short passage. The
  cut lands at its lower end in `base2` and its upper end elsewhere, so about
  2 m² changes rooms. Options: always the narrowest cut; the cut nearest the
  smaller room; or the passage as a piece of its own.
- **Two doors between the same two rooms** read as one room. No map here has
  that case.
- **A smeared map finds no door** (`base1`, doubled walls). Report it as "no
  door found", or try to clean the map first?
- **The output file's format and name.** `design-survey.md` §7 says one
  directory per survey with a JSON or YAML file; this feature has no survey
  yet, only a saved map.

## Out of scope

- Obstacles, the depth layer and "floor checked" (later builder features).
- Doors too narrow to enter and the *not entered* list (F47, deferred).
- Naming rooms (dome_semantic).
- Running during exploration, or on the robot.

## How to Demo

**Setup**: a saved map with a `.pgm` and `.yaml` in `~/.dome/slam_maps/`
(`base3` is the reference). No robot and no ROS nodes running.

**Steps**:
1. Run the builder command on `base3` (the command is named in TF48.4).
2. Open the rooms file and the picture it writes.
3. Run it on `fri01`, `base2`, `base4`, `thu08` and `thu11`.

**Expected output**: for `base3`, one door about 1.1 m wide at the neck and
two rooms of about 22 m² each. The other five maps give the same two rooms
within a few m². `base1` reports no door, and says so plainly.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
