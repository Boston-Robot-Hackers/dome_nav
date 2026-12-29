# TF51 The rest of the hierarchical map: obstacles, floor checked, pass 2 (F51)

**Date Created:** 2026-12-08

Source: `process/02-doc/design-survey.md`. Results longer than a few lines
go in `process/04-tasks/results/TF51-results.md`, under the step's heading.

The tests are written once, in TF51.11, after the behaviour has settled.

## Status

| Step | Title | Status |
|---|---|---|
| TF51.0 | Settle the decisions | done (2026-12-08) |
| TF51.1 | Record depth by hand | not done (needs the robot) |
| TF51.2 | Find the corrected trajectory | not done (waits on TF51.1) |
| TF51.3 | Measure floor coverage | not done (waits on TF51.1) |
| TF51.4 | Settle the output prototype | not done |
| TF51.5 | Depth layer and the camera-looked grid | not done (waits on F37's detector) |
| TF51.6 | Obstacles | not done |
| TF51.7 | Doors marked *not entered* | not done (waits on F47) |
| TF51.8 | The "done" report | not done |
| TF51.9 | Pass 2 start: hand trial | not done (needs the robot) |
| TF51.10 | Pass 2 driving: design note | not done |
| TF51.11 | Tests | not done |
| TF51.12 | Spec, notes and the design note | not done |

## TF51.0 — Settle the decisions

**Description**: Three decisions for the owner, recorded in
`design-survey.md` §7.

- **Camera:** does it support pass 2 at its present mounting? Proposed
  yes (§6, next step 2).
- **Depth recording of the home:** allowed, depth only, no RGB? Proposed
  yes (§8).
- **File layout:** keep F48's files beside the saved map, or move to one
  directory per survey (§7)? Proposed: keep them beside the map and amend
  §7, since F48 and the spec already say so.

**Test**: none; decisions.

**Result 2026-12-08:** all three settled by the owner and recorded in
`design-survey.md` §7.

- **Camera:** yes, at its present mounting.
- **Depth recording:** yes; bags may be copied to the VM or the Mac; kept
  at least until the feature using them is closed. RGB was allowed later
  the same day, for the object-discovery recordings.
- **File layout:** files beside the saved map; §7 amended.

## TF51.1 — Record depth by hand

**Description**: Teleoperate through one room and a doorway with no Nav2
and no explorer running. Record the lidar scan, `/oak/depth`, `/tf`,
`/tf_static` and `/map`. Save the map at the end under a new name.

- `/oak/depth` is published only when `dome_vision_ros` has `camera.depth`
  on (design note §6, step 3). Check it before driving.
- The builder needs depth only. The same session may also record RGB,
  for the object-discovery prototypes (owner, 2026-12-08). That work is
  dome_semantic F38 since 2026-12-18; the shared session is its TF38.2.
- Log power alongside (`dome2/process/02-doc/power_testing.md`): the Pi
  and the OAK-D share one 5 V rail and brown out under load
  (`dome_vision` F69). Run on battery and note the pack voltage.
- Keep the bag: every earlier depth recording was deleted.

**Test**: none feasible; a robot run. Checked by `ros2 bag info` showing
all five topics with messages, and by the saved map having a `.pgm` (I16).

## TF51.2 — Find the corrected trajectory

**Description**: The depth layer must be projected through poses that
match the final map. Find out from TF51.1's recording and saved map where
those poses come from: the saved posegraph, a `slam_toolbox` topic or
service, or the recorded `/tf` if the map did not shift.

State the source read for each claim; the design note marks this
unverified.

**Test**: none; an investigation. Its result fixes what TF51.5 reads, and
TF51.11 tests that reader.

## TF51.3 — Measure floor coverage

**Description**: On TF51.1's recording, with scratch code: what share of
the room's free floor did the camera see on an ordinary drive, at 0.15 to
2 m range and about 42° vertical field?

Report the share, and say whether 90% is a sensible threshold or what
should replace it.

**Test**: none; a measurement with scratch code. The camera-footprint
calculation it settles is tested in TF51.11 as part of TF51.5.

## TF51.4 — Settle the output prototype

**Description**: Before any builder code, make by hand from real data and
agree with the owner:

- the product file with obstacles, per-room floor checked and a
  *not entered* door added to F48's `.rooms.yaml`;
- the picture;
- the printed three-part report;
- the command and its arguments.

Lidar-only obstacles can be prototyped from a saved map today. The depth
parts need TF51.1.

**Test**: none; an agreement.

## TF51.5 — Depth layer and the camera-looked grid

**Description**: A ROS-free module that takes the detector's marks per
depth frame (from F37's detector) and the trajectory from TF51.2, and
writes two grids in the `map` frame:

- depth obstacle cells where the lidar grid shows free, each tied to the
  pose it was seen from;
- cells the camera looked at.

Nothing is computed live.

**Test**: synthetic frames and poses. A mark at a known place lands in
the right cell; a cell outside every camera footprint stays *not
checked*; a mark on a lidar-occupied cell is not added.

## TF51.6 — Obstacles

**Description**: From the lidar grid and the depth layer, list obstacles:
id, footprint, source (lidar, depth, both), kind (freestanding when free
floor surrounds it, else attached to a wall) and room.

Furniture against a wall reads as wall in the lidar slice; that limit
stays and is stated in the output.

**Test**: small hand-drawn grids. A block in the middle of a room is one
freestanding lidar obstacle in that room; a block touching a wall is
attached; a depth mark over a lidar block gives source *both*; an
obstacle is assigned to the room that holds it.

## TF51.7 — Doors marked *not entered*

**Description**: Read the openings seen but not entered from the run's
record, match each again to the final grid (its recorded position is a
hint), and add it as a door with one room and *not entered*. List, with a
reason, the edges that F47 does not record today:

- edges not reached when the cap ended the last pass;
- edges with no look point;
- edges under 5 cells.

Waits on F47 (deferred): the list and where it is kept (session only
today; the telemetry file may be enough).

**Test**: a grid with a gap narrower than the robot and a recorded entry
near it gives one *not entered* door at the gap; an entry that matches no
gap in the final grid is reported, not dropped.

## TF51.8 — The "done" report

**Description**: Print and write the three parts separately: structure
complete, rooms found, floor checked per room against the threshold from
TF51.3. "Done with gaps" lists every gap; no gap is silent.

**Test**: a product with one unchecked room, one unresolved door and one
listed frontier reports each under its own part, and reports "done with
gaps", not "done".

## TF51.9 — Pass 2 start: hand trial

**Description**: Start a second session on a finished map by reusing its
map name, so slam resumes. Record how well it relocalises at the start,
and compare room outlines and door positions before and after
(`build_rooms.py` on both).

**Test**: none feasible; a robot run. Result in `TF51-results.md`.

## TF51.10 — Pass 2 driving: design note

**Description**: Write how the robot would sweep a room's free floor with
the camera footprint (perimeter first, then interior), in room-graph
order, using TF51.3's coverage figure. A section of `design-survey.md`.

No code. Ends with a proposal for the feature that builds it and the spec
change it needs.

**Test**: none; a design.

## TF51.11 — Tests

**Description**: Write the tests named in TF51.5 to TF51.8, plus the
trajectory reader from TF51.2, once TF51.4's prototype is agreed and the
modules have settled.

**Test**: `python3 -m pytest test/` passes with the new tests.

## TF51.12 — Spec, notes and the design note

**Description**: Update the spec's *Map products* for the new layers and
the report; `notes.md` for the command; `design-survey.md` for what is
now done, including its stale status line.

**Test**: none; documents.
