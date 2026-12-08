# F51 — The rest of the hierarchical map: obstacles, floor checked, pass 2

**Priority**: High

**Date Created:** 2026-12-08

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: Everything `process/02-doc/design-survey.md` asks for that
F48 did not build. F48 gave rooms and doors from a saved map. This feature
adds the obstacles, the record of which floor the camera checked, the doors
the robot did not enter, and the report that says how complete a survey is.
It also settles, on paper and by hand trial, how the second pass will work.

The builder stays offline, ROS-free, and adds no node or interface (spec,
*Map products*).

## What it adds to the map product

- **Depth layer** (design note, layer 2). Cells where the depth camera saw
  something between just above the floor and the top of the robot, where
  the lidar grid shows free. Each mark keeps the robot pose it was seen
  from. Built offline from a recording, through the corrected trajectory.
- **Where the camera looked.** A second grid. A cell the camera never saw
  is *not checked*, which is different from *clear*.
- **Obstacles** (layer 3). Each has an id, a footprint in the `map` frame,
  a source (lidar, depth or both), a kind (freestanding or attached to a
  wall) and the room it is in. No labels.
- **Doors marked *not entered*.** A door too narrow for the robot is still
  a door; the room behind it is a room with its floor not checked.
- **The "done" report,** three parts, each reported separately:
  - *structure complete:* no frontier left, apart from ones listed with a
    reason;
  - *rooms found:* every door joins two rooms or is listed as unresolved;
  - *floor checked:* per room, the share of free floor the camera looked
    at, against a threshold (90% to start).

## What it settles before any of that is built

- **The camera** supports pass 2 at its present mounting (settled
  2026-12-08).
- **Depth recording of the home** is allowed, depth only, no RGB (settled
  2026-12-08; design note §7).
- **File layout:** products stay beside the saved map, as F48 writes them
  (settled 2026-12-08; design note §7 amended).
- **The corrected trajectory.** Whether `slam_toolbox` gives out its
  corrected poses in a usable form is unverified in the design note.
- **Floor coverage on an ordinary drive,** measured on a new recording.
  The 90% threshold and the pass 2 path both depend on it.

## Pass 2: design and a hand trial only

- **How pass 2 starts.** Try resuming slam on the same map name by hand,
  and record how well it relocalises and whether the room outlines move.
- **How pass 2 drives inside a room** (the coverage path) is designed as a
  note, not coded.

**No pass 2 driving code is in this feature.** A coverage drive is a new
live behaviour, which the spec does not cover: *Map products* is offline
only. It gets its own feature and a spec change once the design is agreed.

## Depends on

- **F37** for the detector (floor fit per frame, height above it, stripes
  and missing readings). The design note says to build it once, in F37
  first. F37 is in `notdone/`, not started.
- **F47** (deferred) for the list of openings seen but not entered. As
  written, three kinds of edge would still go unlisted: those not reached
  when the cap ends the last pass, those with no look point, and those
  under 5 cells.
- **F50 / I33:** a survey run must end on a current map.
- **I16:** the `.pgm` export still fails on some maps (`f112` has a
  posegraph and no `.pgm`). The builder reads the `.pgm`.

## Out of scope

- The detector itself and the live local-costmap layer (F37).
- Looking into narrow openings (F47).
- Pass 2 driving code (a later feature).
- Naming rooms or objects (dome_semantic).
- Navigating with the map.

## How to Demo

**Setup**: a saved map of a surveyed space with its `.pgm`, and the
recording of the same session (lidar, depth, TF, `/map`). No robot and no
ROS stack running.

**Steps**:
1. Build the product from the map and the recording. The command and its
   arguments are settled with the output prototype in TF51.4.
2. Open the picture written beside the map.
3. Open the product file.

**Expected output**:
1. The command prints the three-part report: structure, rooms, and floor
   checked per room.
2. The picture shows rooms and doors as F48 draws them, plus obstacle
   footprints coloured by source, the floor the camera did not check, and
   any door marked *not entered*.
3. The file lists each obstacle with id, footprint, source, kind and room,
   and each room's checked share of floor.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
