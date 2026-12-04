# Design: surveying a space into a hierarchical map

Date: 2026-11-28, revised 2026-11-30 (data found on the robot; sections 5–6)

Status: **agreed direction, nothing filed, nothing built.** The place graph
has had one probe on real maps (section 6, *Probe result*); the camera is
unmeasured.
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

### Layer 3 — rooms and obstacles

- **Rooms:** regions of free space bounded by walls and doors. Each has an id,
  an outline, an area, and its doors. The room graph (rooms joined by doors)
  is the top of the hierarchy.
- **Doors:** each has a position, a width, and the two rooms it joins (or one
  room and "unresolved").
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

### Known limits

- **Furniture against a wall looks like wall** in a 2D slice. It becomes part
  of the room outline, not an obstacle.
- **Closed doors look like wall.** The room behind one is not found.
- **Glass and mirrors** may leave holes or false free space in layer 1.
- **Open-plan spaces** may come out as one large room. That is acceptable.
- **The camera faces forward** and has a minimum range. Its useful depth range
  and its floor false-alarm rate are **[unverified]**.
- **Obstacles above the robot's height** are ignored.

## 3. The approach: two passes, built offline

### Pass 1 — structure

- Lidar frontier exploration, as today. Its only job is walls and openings.
- It needs to be good enough, not optimal. `design-pass1-scorer.md` holds the
  fix; its stage A, the timeout ceiling (C3), B1 and B2 are probably
  sufficient. **[unverified]** On 11-24, 8 of 17 goals failed on the fixed
  25 s timeout, so that fix is the first one.

### Between the passes — find the rooms

- With the lidar map complete, find doors and rooms (section 4).
- **No circularity:** the room is known before anyone reasons about it.
- **No one-sided doors:** both sides of every door are mapped.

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
- **Door thresholds** (how narrow, how wide either side) will be wrong in some
  homes.
- An alternative if the skeleton proves too noisy: a standard
  distance-transform or morphological room segmentation. **[unverified]**
  which works better on DOME maps.

## 5. Risks

- **The camera may not support pass 2.** It sits about 0.145 m above the
  floor (URDF figure). Its minimum range, useful depth range and floor
  false-alarm rate are **[unverified]**. This is the first thing to test.
  - **The mounting is not fixed** (user, 2026-12-01): the camera can be moved
    up or down or tilted forward, and a second camera can be added. So a poor
    result at the present mounting is a reason to try another, not yet a
    reason to drop pass 2.
- **Pass 1 can still wedge on obstacles below the lidar.** F37 in the local
  costmap is still needed.
- **Recording depth on the Pi may be too heavy.** **[unverified]**
  `dome_vision_ros` used 38% CPU on 11-24 with the Pi at load 6.7. A
  teleoperated bag runs without Nav2 or the explorer, which removes most of
  that load.
- **Two passes take longer** than one. Acceptable for a survey; measure it.
- **Pass 2 drives near walls and furniture**, where Nav2 has already shown
  wedging and standoff problems.
- **Nothing here has been measured,** but data exists on the robot (found
  2026-11-30; none is on the Mac):
  - **12 saved grids,** `~/.dome/slam_maps/*.pgm` (among them `n2302`,
    `n2304`, `f36demo1`, `thu1`). Some may be early snapshots, since I18 means
    the map is not saved on shutdown. Look at each before using it.
  - **15 bags** in `~/bags`. None has depth images; `mon09` has `/scan`,
    `/map` and `/tf`.
  - **Telemetry** for the 11-24 run, in `~/.dome/telemetry/`.

## 6. First steps

1. **Probe the place graph on the saved grids.** No robot needed. Copy the
   grids from the robot (section 5) and check:
   - does the place graph give clean doors and rooms, and how many loops
     before and after clutter filtering;
   - do the size thresholds separate clutter from real islands.
   **Probe result 2026-12-01** (`scratchpad/room_probe/`, picture
   `rooms_all.png`):

   - **The 13 saved `.pgm` grids are unusable:** all are snapshots from the
     first seconds of a run, 4–12 m² (I18). The probe used the last map
     snapshot in three decision files instead (`f41demo1`, `f41demo3`,
     `f41full2`), 40–46 m² each, all partial.
   - **One real opening, found on all three maps.** Cutting there gives two
     rooms of about 20 m² each. The user confirmed it: two large rooms
     joined by an opening about 1.3 m wide.
   - **Clutter erasing is needed:** loops fall from 7–10 to 1–4, and doors
     from 4–7 per map to 1–2.
   - **Two false doors remain:** a 0.7 m gap between clutter that cut
     nothing off, and a 0.58 m gap that split off a 1 m² alcove. A minimum
     room size removes the second.
   - **The door width read 0.9 m, not 1.3 m.** Twice the clearance at the
     narrowest skeleton point reads short on an irregular opening; straight
     across, the grid shows about 1.4 m. Measure wall to wall instead.
   - **Cutting rooms with a wall-to-wall line leaked** on one map. Cutting
     the graph at the door and giving each free cell to its nearest graph
     part worked on all three.
   - Raising the maximum door width from 1.2 m to 2.0 m changed nothing.
   - **Thin evidence:** one doorway, one house, thresholds not tuned. A
     complete map with several rooms and an ordinary narrow door is the next
     test.
2. **Record one bag by hand, for the camera.** Teleoperate the robot through
   one room and a doorway, recording lidar, depth, TF and `/map`. No
   exploration code.
   - The depth image is `/oak/depth`, published by `dome_vision_ros` only when
     its `camera.depth` setting is on (`dome_vision_ros/node.py`).
   - Projection needs the camera intrinsics. The config names
     `/oak/camera_info`; **[unverified]** that it is published and matches
     the depth image. Check with `ros2 topic list` before recording.
   - **Depth only, no RGB** (section 8).
   - Probe offline: what the depth camera sees on the floor, how far out, how
     many false marks on bare floor, and how much floor it covered on an
     ordinary drive.

   **Recording result 2026-12-01** (`~/bags/survey1`, `~/bags/survey2`;
   scripts and pictures in `scratchpad/survey_probe/`; both bags were
   deleted 2026-12-04, so the figures below cannot be recomputed):

   - **The floor is seen well:** a clean plane from 0.37 m to 1.5 m ahead,
     height noise 1–3 mm. Beyond 1.5 m the floor height drifts by 10–65 mm.
   - **Nothing is measured closer than 0.36 m.**
   - **How far a low object is seen depends on the object:**

     | Object (true height) | Seen to | Height read |
     |---|---|---|
     | Brick, printed pattern (78 mm) | 0.6 m | 69–76 mm |
     | Can on its side | 1.1 m, partly to 1.4 m | 63 mm near, 51 mm at 1.3 m |
     | Box (70 mm) | about 1.5 m | 71 mm at 0.6 m, 55 mm at 1.5 m |
     | Ukulele (90 mm) | about 1.9 m | merged with things beside it |

   - **The brick was approached once, the can once;** the box and ukulele
     are single-frame readings. Distances come from odometry anchored on one
     clear frame, not from a floor mark.
   - **Cause of the coarse depth: whole-pixel disparity.** A depth frame
     holds 95 distinct values (34.2 m / 1…95). Steps are about 3 cm at 1 m
     and 12 cm at 2 m; the 0.36 m minimum is disparity 95. `dome_vision`
     sets neither subpixel nor extended disparity. Filed there as **F72**.
   - **F72 measured 2026-12-01** (`~/bags/f72_appr_ext`, `f72_appr_ext2`;
     full table in `dome_vision` TF72.3). With extended disparity on:
     - **The near limit is fixed:** the box is a solid block from 2.0 m down
       to 0.15 m. Extended disparity is now the robot default.
     - **The patterned brick is poorly seen at every range,** 2.0 m to
       0.2 m: thin horizontal stripes covering 16–26% of its face, the rest
       no reading. The "seen to 0.6 m" row above understates it near and
       overstates it far. This is the printed pattern, not range.
     - **Box, ukulele and upright can are seen further than the table
       above says** (box and ukulele from 2.0 m, can from 1.4 m). Those
       earlier figures were single-frame readings.
     - **Subpixel stays off:** no gain on floor noise, and with extended it
       turns the median filter off.
   - **`/oak/camera_info` does not describe the depth image.** It is for the
     512×512 colour preview; the depth image is 1920×1080. The floor fit
     with the lens at 0.145 m (measured by the user) gives a focal length of
     about 1,390 px, so about 42° vertically.
   - **The horizon row moves from frame to frame** (420–497), so the floor
     must be fitted on each frame.
   - **False alarm:** white tape on the carpet reads as 3–5 cm high.
   - **Raising the camera does not help depth steps.** In a model of one
     depth step, the height error grows in proportion to camera height
     (4 mm at 1 m at the present mount, 14 mm at 0.45 m with 30° tilt). The
     model says nothing about the brick pattern.
   - **Mounting recommendation (2026-12-01): no change.** The near limit
     was the one thing a new mount might have fixed, and the setting fixes
     it. The brick is a pattern problem. **Untested:** whether a tilted or
     rolled camera sees the brick pattern better.
   - **For the obstacle detector:** stripes plus missing readings above the
     floor must count as an obstacle; a solid block cannot be required.
3. **Decide.** If the camera can't check the floor at its present mounting,
   try another height or tilt, or a second camera (section 5), and record
   again. Pass 2 and layer 2 are dropped only if no mounting works. If it can, file features: the offline builder first, pass 2
   driving second.

Stage A of `design-pass1-scorer.md` can go ahead in parallel.

## 7. Decisions made (2026-11-28)

- **Layers:** the three in section 2. The place graph is a tool only.
- **File format:** one directory per survey, holding the grid, the depth
  layer, and a JSON or YAML file for rooms, doors and obstacles. The grid
  export fails on some runs (I16) and must be fixed or worked round.
- **Floor-checked threshold:** 90% of each room's free floor, to be revised
  after the first recording.
- **Where it is built:** offline on the Mac or VM first; live later if needed.
- **Where the code lives: no new repo.** The builder goes in the `dome_nav`
  repo, as ROS-free modules in the style of F39.

## 8. Open questions

- CLAUDE.md and F35 say `dome_nav` is navigation primitives only. A map
  builder stretches that. Settle it when the first feature is filed: amend the
  scope statement, or keep the builder as an offline tool under `tools/`.
  **Recommended:** ROS-free modules in the package, and the scope statement
  amended to add offline map products. Code under `tools/` alone is easy to
  leave untested.
- May the robot record depth images of the home to its own disk?
  **Recommended:** yes, depth only. No RGB is recorded, which removes most of
  the concern.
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
