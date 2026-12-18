# Design: surveying a space into a hierarchical map

**Version:** 5

**Last edited:** 2026-12-18

Date: 2026-11-28, revised 2026-11-30, 2026-12-07, and **2026-12-18** (status
brought up to date; the design itself is unchanged)

Status: **agreed direction, built in part.**

- **Rooms and doors are built** (F48, done): `tools/build_rooms.py <map>`
  writes `<map>.rooms.yaml` and `<map>.rooms.png`. **It finds a door by
  wall-to-wall cuts that split the free floor, not by the place graph of
  section 4** (spec, *Map products*). Section 4 is kept as the design that
  was probed.
- **Everything else here is F51,** not started beyond its decisions
  (TF51.0): the depth layer, obstacles, doors marked *not entered*, the
  "done" report, and pass 2.
- **Pass 1 finishes a run** (F46). Low obstacles are marked from depth, live,
  in the local costmap (F37, done 2026-12-15). Looking into openings the
  robot can't enter (F47) is **deferred**, so the *not entered* list has no
  source today; a map that stops updating after short moves is F50.
- **The camera is measured** (section 6; `design-survey-results.md`) and can
  check the floor. How much floor an ordinary drive covers is not measured.
- **No depth recording exists yet** (F51's TF51.1 waits on a robot session).

This is the single current design note for surveying. It replaces seven
earlier notes (section 12). The pass 1 scorer fix has its own file,
`design-pass1-scorer.md`.

Claims marked **[unverified]** were not checked against code, logs or
hardware.

## 1. Goal

A survey run ends with **one hierarchical map of the space**: its rooms, the
openings between them, and every obstacle the robot's sensors can detect.

- Naming objects or rooms, and navigating with the map, are not wanted yet.
- Everything else (which goal to drive to, in what order, how fast) is a
  means to this product and is judged by it.

The earlier notes all answered "which frontier next?" and measured time to
95% of lidar-known area. That can be perfect on a map with no rooms and no
low obstacles, which is why the direction changed.

## 2. The map product

Three layers, all in the `map` frame.

### Layer 1 — occupancy grid

- The `slam_toolbox` grid: free, occupied, unknown, at 0.05 m.
- Source: the lidar, one horizontal slice about 0.175 m above the floor (URDF
  figure, not measured on the robot).
- It shows walls and anything that crosses the lidar plane.

### Layer 2 — depth obstacles

- Cells where the depth camera saw something in the height band from just
  above the floor to the top of the robot, and the lidar grid shows free.
- Each mark is tied to **the robot pose it was seen from**, so it can be
  redrawn after loop closure moves the map.
- **Record only, project offline:** the run records raw depth and `/tf`. The
  builder projects each frame through the final corrected trajectory, so
  nothing is computed live. **[unverified]** that `slam_toolbox` gives out
  its corrected poses in a usable form.
- A second grid records **where the camera has looked**. A cell the camera
  never saw is "not checked", which is different from "clear".
- It stays out of the global costmap, so it cannot bring back I17.
- **One detector, shared with F37** (added 2026-12-07). F37 (live, local
  costmap) and this layer (offline) both need a floor fit, height above it,
  and stripes plus missing readings counted as an obstacle (section 6).
  **F37 is built** (2026-12-15); this layer reuses its detector (F51's
  TF51.5). **[unverified]** how much of F37's code is a ROS-free module that
  the offline builder can call as it is.

### Layer 3 — rooms and obstacles

- **Rooms:** regions of free space bounded by walls and doors. Each has an id,
  an outline, an area, and its doors. The room graph (rooms joined by doors)
  is the top of the hierarchy.
- **Doors:** each has a position, a width, and the two rooms it joins (or one
  room and "unresolved").
  - **A door too narrow for the robot is still a door** (added 2026-12-07).
    It is marked *not entered*. The room behind it is a room, with its floor
    reported as not checked. The source is F47's list of places seen but not
    entered (position, entrance, measured gap width).
  - **The listed position is a hint, not a fact.** It was written in the
    map as it stood during the run; loop closure or a resumed session moves
    the map. The builder matches each entry again to the final grid.
- **Obstacles:** each belongs to one room and has:
  - an id and a footprint (outline in the `map` frame);
  - a source: lidar, depth, or both;
  - a kind: freestanding (floor all round it) or attached to a wall.
- No labels. An obstacle is a shape, not "a chair". Naming belongs to
  `dome_semantic`.

### What "done" means

A survey is done when all three hold, and it reports each one separately:

- **Structure complete.** No frontier remains, apart from ones listed as
  unresolved with a reason.
- **Rooms found.** Every region of free space belongs to a room, and every
  door joins two rooms or is listed as leading to unresolved space.
- **Floor checked.** In each room, the camera has looked at 90% of the free
  floor (a starting value). The unchecked remainder is reported per room.

"Done with gaps" is a normal result. A silent gap is a failure.

**Pass 1 fails this today:** it ends `EXPLORED_DONE` beside edges it has
settled without listing them (I32). `session_end` now gives a count,
`frontiers_left` (I38), and no list. F47 was to be the cure and is deferred
(2026-12-08). Even as written (TF47.5) it lists only an edge that was looked
at and still has space beyond. Three kinds would still vanish unlisted:

- edges not reached when the cap ends the last pass (15 looks or 300 s);
- edges with no look point;
- edges under 5 cells.

Each needs a line in the run's report, with its reason. F51's TF51.7 and
TF51.8 (the *not entered* doors and the "done" report) wait on this.

### Known limits

- **Furniture against a wall looks like wall** in a 2D slice. It becomes part
  of the room outline, not an obstacle.
- **Closed doors look like wall.** The room behind one is not found.
- **Glass and mirrors** may leave holes or false free space in layer 1.
- **Open-plan spaces** may come out as one large room. That is acceptable.
- **The camera faces forward** and sees from 0.15 m to about 2 m (section
  6). Printed patterns are poorly seen; pale tape on carpet reads as 3–5 cm
  high.
- **Obstacles above the robot's height** are ignored.

## 3. The approach: two passes, built offline

### Pass 1 — structure

- Lidar frontier exploration, as today. Its only job is walls and openings.
- It needs to be good enough, not optimal. `design-pass1-scorer.md` holds
  the plan.
- **State 2026-12-18:** runs finish (`thu11` and `fri01` ended
  `EXPLORED_DONE`; owner's coverage estimate for `fri01` 85%). Low obstacles
  no longer end runs (F37). For a survey, pass 1 still lacks:
  - a list of the openings it did not enter (F47, deferred);
  - a guard against ending on a stale map (F50, low priority);
  - reliability: Nav2 shutting down mid-run (I42) and the open issues in
    `current.md`.
- The scorer change (B2) is not needed for the map product unless replay
  shows it; it saves travel, not rooms.

### Between the passes — find the rooms

- With the lidar map complete, find doors and rooms (section 4).
- **No circularity:** the room is known before anyone reasons about it.
- **No one-sided doors:** both sides of every door are mapped, except doors
  marked *not entered* (section 2).

### How pass 2 starts (open, added 2026-12-07)

Rooms are found offline, so pass 2 is a **second session on the pass 1
map**. Nothing above says how the robot gets its pose in that map. Two ways:

- **Resume slam on the same map name.** A reused name already resumes the old
  map. No new code, and the map keeps improving. **[unverified]** how well
  slam relocalises at the start, and whether the resumed map shifts enough
  to move the room outlines.
- **Localise on the saved map (AMCL).** Blocked by F36 TF36.3, and by
  `dome_mission` I02 (no `amcl` in the explore stack).

**Recommended:** resume slam; try it by hand before pass 2 is designed.

Finding rooms live at the end of pass 1, in the same session, avoids the
question but puts `scipy` and the place graph on the robot or the VM. Not
ruled out; the explorer already runs on the VM.

### Pass 2 — obstacle coverage

- Visit rooms in room-graph order, one at a time.
- In each room, drive so the depth camera's footprint sweeps the free floor:
  the perimeter first, then the interior. "Observed" means *seen by the
  camera*, not by the lidar.
- A 10 m lidar sees a room from one spot. A forward camera with a few metres
  of useful depth does not, so the coverage drive earns its time.
- Record depth marks and the where-the-camera-looked grid (layer 2).

### Build the product offline

- The map is not yet used for navigation, so nothing forces layers 2 and 3 to
  be built live on the Pi.
- Record scans, depth, TF and poses during the run. Build on the Mac or VM.
- Heavy compute stays off the Pi, every algorithm change is a re-run on the
  same recording, and nothing depends on the wifi link (I19).

## 4. Finding rooms: the place graph

**The place graph is a tool, not a layer.** It is built, used to find doors
and rooms, and discarded. It is unstable (a small map change moves its nodes)
and means little in large open rooms. It can be promoted later if navigation
wants it.

### What it is

Shrink the free space inward from every wall at the same rate. What remains is
a thin line down the middle of each corridor and room: the *skeleton* (medial
axis). Written as a graph:

- **Nodes:** junctions (three or more branches meet) and branch ends.
- **Edges:** the paths between nodes, each with a length and its narrowest
  clearance.

A **door** is an edge that is narrow in the middle and wide at both ends.
Cutting the graph at the doors leaves the **rooms**.

### How it is computed

1. Take the grid. Treat occupied and unknown cells as "not free".
2. Erase clutter (below) on this working copy only.
3. Distance transform: each free cell gets its distance to the nearest
   non-free cell.
4. Thin the free region to a one-cell-wide line (Zhang–Suen, or the ridge of
   the distance transform).
5. Prune spurs: drop branches shorter than about 0.5 m.
6. Walk the line and extract nodes and edges.

It needs `scipy` and `scikit-image` or equivalent. Built offline, so the Pi
need not have them.

### Islands

The skeleton goes round an island on both sides, so **every island becomes a
loop**.

| Island | Example | Treatment |
|---|---|---|
| Clutter | chair and table legs, bins | Erase occupied groups below about 0.3 m across before thinning |
| Medium | a sofa | Collapse a loop with small enclosed area into one node |
| Large | a kitchen island, a stairwell | Keep the loop |

The erased shapes are not lost: they stay in layer 1 and become obstacles in
layer 3. A table usually shows as four leg dots in the lidar plane.

### Pitfalls

- **Big open rooms** give a star or a loop with no real meaning. Prune by
  clearance.
- **Thin-wall leaks:** a one-cell lidar dropout makes a fake edge. Require
  edge clearance of at least `robot_radius`.
  - **That rule also erases real doors too narrow to enter** (2026-12-07).
    Those come from F47's list instead, not from the skeleton: the list
    gives the entrance, and the free space seen beyond it is cut off as its
    own room.
- **Door thresholds** (how narrow, how wide either side) will be wrong in some
  homes.
- An alternative if the skeleton proves too noisy: a standard
  distance-transform or morphological room segmentation. **[unverified]**
  which works better on DOME maps.

## 5. Risks

- **The camera may not support pass 2.** Largely answered 2026-12-01
  (section 6): the lens is 0.145 m above the floor (measured by the user),
  and with extended disparity it sees the floor and solid low objects from
  0.15 m to about 2 m. Still open: printed patterns are poorly seen, pale
  tape reads as an obstacle, and **floor coverage on an ordinary drive is
  not measured**.
  - **The mounting is not fixed** (user, 2026-12-01): the camera can be moved
    up or down or tilted forward, and a second camera can be added. So a poor
    result at the present mounting is a reason to try another, not yet a
    reason to drop pass 2.
- **Pass 1 can still wedge on flat things** (a cable, a sock). F37 marks
  what is 4 cm or taller; flatter clutter is F54, deferred.
- **Recording depth on the Pi may be too heavy.** **[unverified]**
  `dome_vision_ros` used 38% CPU on 11-24 with the Pi at load 6.7. A
  teleoperated bag runs without Nav2 or the explorer, which removes most of
  that load.
- **Two passes take longer** than one. Acceptable for a survey; measure it.
- **Pass 2 drives near walls and furniture**, where Nav2 has already shown
  wedging and standoff problems.
- **The pass 2 start is undesigned** (section 3, *How pass 2 starts*).
- **Data on hand (read 2026-12-07; not read again since).** Bags now go in
  `~/.dome/bags/`, and maps made after this date are not listed below. The
  grids and bags found on 2026-11-30 were
  deleted on 2026-12-04 (`history.md`), and so were the depth recordings.
  - **Saved maps** in `~/.dome/slam_maps/` on the robot (read 2026-12-07):
    `f11` and `f11b`–`f11f` each have a `.pgm`, and so does `fri01`. `thu08`
    and `thu11` have a posegraph; their `.pgm` was not checked. The map is
    now saved at session end (F44; I18 closed). **[unverified]** which of
    the `f11` series are complete.
  - **Telemetry, decisions and snapshots files** for every run were kept, so
    the last map snapshot of a run can still be read (as the probe did).
  - **No depth recording exists,** the F72 bags included. Record again
    before the detector is built.

## 6. First steps

Steps 1 and 2 of the first plan are done. Their measurements are in
`design-survey-results.md`; the conclusions are here. **The steps under
*Next* are now F51's tasks** (TF51.1 to TF51.3); its task file is the place
to see what is open.

### Done

**The place graph, probed on three partial maps (2026-12-01).**

- **One real opening, found on all three maps** and confirmed by the user.
  Cutting there gives two rooms of about 20 m² each.
- **Clutter erasing is needed:** loops fall from 7–10 to 1–4.
- **Two false doors remained.** A minimum room size removes one of them.
- **Measure a door wall to wall,** not as twice the skeleton clearance (it
  read 0.9 m for a 1.3 m opening).
- **Cut rooms on the graph,** giving each free cell to its nearest graph
  part. A wall-to-wall cut line leaked on one map.
- **Thin evidence:** one doorway, one house, thresholds not tuned.

**The depth camera, recorded and measured (2026-12-01, `dome_vision` F72).**

- **With extended disparity (now the robot default) it sees the floor and
  solid low objects from 0.15 m to about 2 m.** The floor is a clean plane
  to 1.5 m; beyond that its height drifts by 10–65 mm.
- **Printed patterns are poorly seen** at every range, and **pale tape on
  carpet reads as 3–5 cm high.**
- **The floor must be fitted on each frame;** the horizon row moves.
- **`/oak/camera_info` does not describe the depth image.** The fit gives a
  focal length of about 1,390 px, about 42° vertically.
- **Mounting: no change.**
- **For the detector:** stripes plus missing readings above the floor count
  as an obstacle; a solid block cannot be required.
- **Every bag behind these figures is deleted,** the F72 bags included
  (`~/bags` on the robot, read 2026-12-07). They cannot be recomputed.

### Next

1. **Probe the place graph on a complete map.** No robot needed.
   **Overtaken:** F48 built rooms and doors by wall-to-wall cuts and ran it
   on every saved map with a `.pgm` (`TF48-results.md`, 2026-12-08). Those
   maps are all of one floor, with one or two doors; a house of many rooms
   and a narrow door are still untried.
   - `fri01` has a saved `.pgm` on the robot, and `thu11` and `fri01` both
     ended `EXPLORED_DONE`. **[unverified]** that their last map snapshots
     are still on the VM.
   - The `f11` series has openings the robot did not enter, for the *not
     entered* door class.
   - Check: several rooms, an ordinary narrow door, and whether the size
     thresholds hold without tuning to one house.
2. **Decide: does the camera support pass 2?**
   **Confirmed by the owner 2026-12-08: it does, at its present
   mounting.** Pass 2 and layer 2 stay. The evidence is the F72 measurement.
   Order of features:

   1. the shared detector, inside F37 (section 2, layer 2): **done**;
   2. the offline builder, rooms first (it needs no camera): **rooms done
      (F48)**, the rest is F51;
   3. pass 2 driving, after *How pass 2 starts* is settled: F51's TF51.9
      and TF51.10.
3. **Record depth again, by hand** (F51's TF51.1; not done).
   Teleoperate through one room and a doorway, recording lidar, depth, TF
   and `/map`. No exploration code.
   - The depth image is `/oak/depth`, published by `dome_vision_ros` only
     when its `camera.depth` setting is on (`dome_vision_ros/node.py`).
   - **Depth only, no RGB** (section 8).
4. **Measure floor coverage** on that recording: how much free floor the
   camera saw on an ordinary drive, at 0.15–2 m range and about 42° vertical
   field. The 90% floor-checked threshold and the pass 2 path both depend on
   it.

## 7. Decisions made (2026-11-28)

- **Layers:** the three in section 2. The place graph is a tool only.
- **File format (changed 2026-12-08):** products are files beside the saved
  map, as F48 writes them (`<map>.rooms.yaml`, `<map>.rooms.png`), not one
  directory per survey. Later layers follow the same pattern. The grid
  export fails on some runs (I16) and must be fixed or worked round.
- **Floor-checked threshold:** 90% of each room's free floor, to be revised
  after the first recording.
- **Where it is built:** offline on the Mac or VM first; live later if needed.
- **Where the code lives: no new repo.** The builder goes in the `dome_nav`
  repo, as ROS-free modules in the style of F39.

Added 2026-12-08 (F51, TF51.0), by the owner:

- **The camera supports pass 2 at its present mounting.**
- **The robot may record depth of the home.**
  - Depth only (`/oak/depth`) for the map builder. **RGB may be recorded
    too, for the object-discovery recordings** (owner, later on 2026-12-08;
    that work needs colour crops). Same copying and retention rules.
  - The bags may be copied to the VM or the Mac for building.
  - A recording is kept at least until the feature that uses it is closed.
    The recordings of 2026-12-01 were deleted on 2026-12-04, and their
    measurements cannot be recomputed.

## 8. Open questions

- **Settled 2026-12-08:** the scope statement is amended (spec, *Map
  products*; F48). The original question follows.
- CLAUDE.md and F35 say `dome_nav` is navigation primitives only. A map
  builder stretches that. Settle it when the first feature is filed: amend the
  scope statement, or keep the builder as an offline tool under `tools/`.
  **Recommended:** ROS-free modules in the package, and the scope statement
  amended to add offline map products. Code under `tools/` alone is easy to
  leave untested.
- **Settled 2026-12-08** (section 7): the robot may record depth images of
  the home, and RGB for the object-discovery recordings.
- **F47 keeps its *not entered* list for the session only,** and F47 is
  deferred. The builder needs it. The run's telemetry file may be enough, since the builder works
  offline from recordings; say so in the builder's feature. The edges F47
  never looked at must be in that file too (section 2, *What "done" means*).
- How pass 2 gets its pose in the pass 1 map (section 3).
- How pass 2 drives inside a room (the coverage path) is not designed.
- Skeleton on the raw grid, or a downsampled one (0.10 m) for less noise?

## 9. Considered and dropped

- **Room-led driving on a partial map** (perimeter and interior phases while
  the map is still unknown). Circular: the room is only known after it is
  driven, and a door seen from one side looks like any gap. The idea survives
  as pass 2, on a finished map.
- **Depth-first driving along the skeleton** during exploration. Not needed
  once rooms are found after pass 1. It remains an option if pass 1 still
  wanders after the scorer fix.
- **A vision-language model judging frontiers.** A missed doorway loses a
  room silently; the camera sits below the lidar plane, so it sees nothing
  the lidar is blocked from; a hosted model needs the strained wifi link and
  sends images of a home to a third party.
- **Camera-only exit seeking** (no lidar frontiers). Same asymmetry: 90%
  detection over six doorways finds all of them only about 53% of the time.
- **A persistent depth layer in the global costmap.** It risks I17 (marks
  trapping a stopped robot). Layer 2 is kept beside the costmaps instead.
- **Closing a frontier for good because it was seen.** The map updates every
  10 s and only after movement, so "seen and still unknown" is often just
  stale. Parking with a freshness guard replaced it (pass 1 note, stage D).
- **An offline closed-loop simulator.** It flatters any algorithm unless it
  models map delay, goal tolerance and timeouts. Decision replay replaced it.

## 10. Parked ideas

- **Ultrasonic sensors.** Sound reflects off glass, mirrors and black
  surfaces that fool the lidar. **Revive when** failed frontiers are seen to
  cluster at windows, glass doors or mirrors. First test: one sensor on a
  separate microcontroller (not the Waveshare base board), logged beside the
  lidar while facing glass, a mirror, a black surface and a plain wall. An
  HC-SR04's 5 V echo pin needs a divider on a 3.3 V board.
- **A second, low-mounted lidar** for the band below 0.175 m. Not examined.
- **Frontiers from the global costmap** instead of `/map`: goals would land in
  navigable space without the nudge. Unknown is 255 there, not -1.
- **Adaptive goal distance:** skip frontiers the lidar will uncover anyway on
  the way to a farther goal.
- **Tour planning:** order all frontiers as a shortest tour, not greedy
  next-best.
- **Expected gain behind a frontier:** size the unknown region it opens onto.
- **Why a frontier exists:** range limit, shadow, dropout or too-narrow gap,
  each wanting a different action.
- **Building priors:** dominant wall directions, gaps in straight walls as
  likely doors.
- **Active SLAM:** revisit a known place when the pose graph has gone long
  without a loop closure.

## 11. Prior art

Read in full:

- **Bao et al., "Topology-based Visual Active Room Segmentation", ICRA 2025.**
  Door candidates by ray casting, filtered by an RGB door detector; a room
  graph. Simulator only. 363 s and 93.7% coverage against 463 s and 94.6% for
  a basic frontier method.
  <https://freeformrobotics.org/wp-content/uploads/2025/04/ICRA2025_Segmentation.pdf>

Known only from search summaries, so **[unverified]**:

- VLFM, frontiers ranked by a vision-language model:
  <https://arxiv.org/pdf/2312.03275>
- NoMaD, image-based exploration with a topological graph:
  <https://arxiv.org/pdf/2310.07896>
- Antonazzi et al., door detectors from a robot's viewpoint:
  <https://arxiv.org/abs/2203.03959v1>
- CapNav, vision-language models and tight passages:
  <https://arxiv.org/pdf/2602.18424>

## 12. Where this came from

Consolidated on 2026-11-28 from seven notes, now deleted. The originals are
in git:

| Deleted note | Last commit holding it |
|---|---|
| `design-room-exploration.md`, `design-camera-exploration.md` | `2c494e9` (added in `f5de391`) |
| `design-exploration-review.md` | `2c494e9` (added in `6139c05`) |
| `design-skeleton-exploration.md`, `design-ultrasonic-sensing.md` | `2c494e9` |
| `design-map-product.md`, `design-two-pass-survey.md` | never committed; merged here whole |

`design-exploration-proposal.md` was trimmed and renamed
`design-pass1-scorer.md`. The review's verified facts moved to `notes.md`
(*Exploration facts*).
