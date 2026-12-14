# TF37 results

## TF37.0 — Survey the depth stream on the robot (2026-12-10)

dome_vision ran alone (no base, no Nav2), robot stationary, one scene.
Summary and durable facts: `process/02-doc/notes.md`, *OAK-D depth stream*.

### Stream

| | |
|---|---|
| `/oak/depth` | 1920x1080, `16UC1` (mm), 4,147,200 bytes, frame `camera_link` |
| Rate | 9.8 Hz (146 messages in 15 s) |
| QoS | best-effort, volatile |
| `/oak/camera_info` | 512x512, `fx` = `fy` = 493.9, `cx` 257.1, `cy` 255.7, no distortion |
| Valid pixels | 84% (60% in the bottom sixth of the image) |
| Depth range in scene | min 0.311 m, median 1.71 m, 99th percentile 4.89 m |

### Floor check

**Corrected 2026-12-10.** The first version of this table used intrinsics
scaled from `/oak/camera_info`, whose focal length is wrong (dome_vision
I08), and concluded the camera was 4 cm higher than the URDF says. It is
not. Redone with the camera's calibration for 1920x1080 (`fx` 1373.1, `cx`
963.1, `cy` 539.1); the frame is a 21-frame median of the same scene.

A plane fitted to the floor: camera **0.142 m** above it (URDF 0.145),
pitched **3.9 degrees** down (URDF 5.0), residual 1.2 mm.

Floor height above where the URDF puts the floor, by distance ahead of
`base_link`:

| Distance | With the URDF pitch (5.0): median (5th to 95th) | With the fitted pitch (3.86) |
|---|---|---|
| 0.2 to 0.5 m | -0.004 m (-0.006 to -0.002) | +0.003 m (0.000 to +0.005) |
| 0.5 to 1.0 m | -0.008 m (-0.013 to -0.004) | +0.003 m (+0.001 to +0.005) |
| 1.0 to 1.5 m | -0.018 m (-0.029 to -0.012) | +0.003 m (-0.005 to +0.007) |
| 1.5 to 2.5 m | -0.024 m (-0.042 to +0.063) | +0.008 m (-0.013 to +0.062) |

- Nearest floor point: 0.44 m ahead of `base_link`.
- The upper percentiles past 1.5 m may include real objects; the scene was
  not controlled.
- Neither the height nor the pitch was checked with a physical measurement.

### CPU (percent of one core)

| | dome_vision | subscriber |
|---|---|---|
| No depth subscriber | 12 | |
| One Python subscriber, strides the image by 8 | 23 | 16 |

### What this changes in the plan

- **TF37.1 as written does not work.** `point_cloud_xyz` needs a
  `CameraInfo` that matches the depth image, and there is none.
- **The camera pitch needs settling before TF37.2.** One degree of pitch
  error is 2 cm of floor height at 1.5 m.
- **A 2-megapixel cloud at 10 Hz is not affordable.** The depth has to be
  made small before it crosses DDS, which only dome_vision can do.
- **Not measured:** TF `base_link` to `camera_link` live (base was not
  running; the URDF was read instead), and CPU with Nav2 running.

## TF37.1 — Depth → point cloud (2026-12-10)

`bl dome_nav robot.launch.py --unit depth_cloud`, with dome_vision running
alone (no base, so no TF and no costmap yet).

| | |
|---|---|
| `/dome_nav/depth_points` | 320x180 organised cloud, `x y z` floats, frame `camera_link` |
| Rate | 10.0 Hz |
| Size | 921,600 bytes a message; invalid pixels are NaN (about 45,900 real points) |
| Nearest point | 0.197 m |
| CPU, percent of one core | cloud node 2.4, dome_vision 13.8, a Python subscriber 2.6 |

Three things had to be right before any cloud came out:

- **Topic names.** On Kilted the node subscribes to `image_rect` and
  `camera_info`, not `depth/image_rect`.
- **The camera info trap.** The node looks for camera info beside the
  image, which for `/oak/depth_small` is `/oak/camera_info`: the colour
  preview's. It subscribed to that without complaint. The unit remaps
  `/oak/camera_info` to `/oak/depth_small/camera_info`, and a test holds it.
- **QoS.** The node subscribes to camera info *reliably*, and dome_vision
  published it best-effort, so the two never paired (10 images, 0 camera
  infos). dome_vision now publishes that one topic reliably.

**Not measured:** the cloud in `base_link` (needs base for TF), and CPU
with Nav2 reading it. The cloud is eight times the size of the depth image
it comes from; if moving it to the costmap costs too much, the options are
a larger `depth_small_factor` in dome_vision or loading the node into
Nav2's container.


## TF37.2 — cloud in the local costmap (live, 2026-12-10)

Robot idle, no goal. Vision, `depth_cloud` unit, `nav2` unit, base, and a
stand-in map-to-odom transform. Two cans at 0.34 m and 0.44 m ahead.

### Nav2 ignores the 320×180 cloud

- **320×180 cloud (0.92 MB): 0 cells marked**, on three fresh Nav2 starts.
  The cloud itself was right (cans 4–13 cm high in `odom`, floor at +0.4 cm)
  and the costmap was subscribed.
- **160×90 cloud (0.23 MB): 14–22 cells marked**, on the same Nav2, by
  restarting only dome_vision with `depth_small_factor: 4`.
- Cause not established. Guess: large best-effort messages lost on the way
  into the Nav2 container. Python subscribers received the large cloud.

### Marking and clearing (160×90)

- **Marked:** the cans, in the three voxel layers below the lidar plane
  (0–15 cm), at 0.34 m and 0.44 m. A few stray cells behind each can, out to
  about 0.9 m.
- **Cleared:** after the cans were taken away, layers 5–15 cm went from 29
  cells to 0 in the zone 0.2–1.0 m ahead; layer 0–5 cm from 7 to 2, then 0 on
  the next reading.

### Stray marks on an empty floor

Five readings a few seconds apart: 6–13 low cells marked each time.

- Two cells at 1.48 m ahead, 0.55 m left were marked in all five (probably a
  real object; not checked).
- 27 other cells came and went. Most are beyond 1.1 m; a single cell near
  0.33 m appeared in two of five readings.
- In the cloud, per frame, 0.2–0.5 m ahead: median 2 points above 4 cm (max
  8), heights up to 8 cm. Raising the floor cut to 6 cm leaves median 0, max 5.

### Load

Whole stack, idle: Pi about 26% busy; dome_vision 19% of a core; no throttling.
Not measured while driving.

### After the default changed to 4

dome_vision's `depth_small_factor` default and robot config set to 4
(160×90, `fx` 114.4). With the shipped config and a fresh Nav2, the costmap
marks low cells again (6, all strays on the empty floor). The cans were not
put back for this run.

### Marking from 6 cm instead of 4 cm: no gain

Eight readings of the empty floor at `min_obstacle_height: 0.06`: 5, 7, 8, 9,
9, 9, 16 and 36 low cells marked (4 cm gave 6–13 over five readings).

- Four cells at 1.36 m ahead were marked in every reading (probably a real
  object; not checked).
- Stray cells still appeared at 0.32–0.82 m in four of the eight readings.
- **Put back to 0.04.** The strays are not a height problem; they need a
  filter on point count per cell.

## TF37.2 — where the strays come from (2026-12-10, evening)

40 full-size depth frames (640×360) of an empty carpet, robot still, vision
alone. Each frame was shrunk 4× by the shipped rule and cut at 4 cm to 30 cm,
within 1.5 m, using the URDF camera pose. Counts are blocks of the 160×90
image, not costmap cells.

### Not single pixels

Keeping the 2nd, 3rd or 4th nearest pixel of each 4×4 block instead of the
nearest: median 26, 22 and 18 marking blocks per frame, against 30. Most
stray blocks hold four or more high pixels. **A change to the shrink rule
does not fix it.**

### They flicker

| Distance ahead | Marked in one frame | Two frames in a row | Three in a row |
|---|---|---|---|
| under 0.8 m | median 4, in 85% of frames | in 10% of frames | never |
| 0.8 to 1.2 m | median 4, in 85% | in 38% | in 24% (2 blocks at most) |
| 1.2 to 1.5 m | median 21 | median 8 | median 3 |

- The 1.2 to 1.5 m band is mostly a real thing: a pillar base and the gap
  under a fridge at 1.6 to 1.9 m, whose readings drift inside the 1.5 m limit.
- A median over 3 or 5 frames does not help (26 and 22): the stray blocks
  mostly have no reading in the other frames, so there is nothing to outvote
  them.

### Where the near ones are

- The bottom 40 rows of the depth image (floor at 0.34 to 0.36 m of depth)
  have a reading in only 45 to 76% of frames; the rows above, 90 to 100%.
- `extended_disparity` is already on, so this is not the 0.36 m limit.
  Cause not established.

### What it points to

A filter in time: mark a block only if it read above the floor in 3 frames
in a row (0.3 s at 10 Hz). Not tried on a moving robot, where the image
shifts between frames. Not tried with a can in view.

## TF37.2 — the filter replayed by hand, then built (2026-12-11)

Captures of `/oak/depth_small` (160×90), replayed with the rule "inside the
marking band (4 to 30 cm high, within 1.5 m) in the same block for 3 frames
in a row". Yesterday's scripts and frames were lost to a reboot and rewritten.

### Strays near the robot, robot still

Share of frames with any mark under 0.8 m ahead, in four poses:

| Pose | No filter | Three in a row |
|---|---|---|
| 1 (60 frames) | 53% | 3% |
| 2 (100 frames) | 74% | 11% |
| 3 (103 frames) | not recorded | 12% |
| 4 (100 frames) | 99% | 24% (7 blocks at most) |

The rule removes most strays, not all. What differs between poses is not
established.

### A can, robot still

A can with its front 0.66 m from the lens (tape), 0.79 m from `base_link`.
Depth put it at 0.78 to 0.83 m, 7 cm wide, 12 cm tall.

- No filter: median 164 blocks. Three in a row: median 155, never under 146.
- In a second capture at 1.04 m: 91% of its blocks kept.
- The first mark is delayed by two frames (0.2 s).

### A can, robot turning

One full circle at 17 to 22 degrees a second; the can crossed the view in 5
frames at full rate.

- The image shifts 3.6 blocks a frame at 0.3 rad/s.
- The rule kept 0 to 18 of the can's 110 or so blocks, about 10%.
- **The rule drops a narrow object while the robot turns.** Five frames is a
  small sample, but it agrees with the arithmetic.

### A floor-cell rule, tried and not adopted

The same rule on 5 cm floor squares, followed with odometry yaw:

- Kept 73% of the can's blocks over the 8 frames it crossed the view.
- Strays, robot still: 2%, 8% and **51%** of frames in poses 1 to 3 (the
  image rule: 3%, 11%, 12%). The 51% is not explained; a likely cause is a
  stray that moves between neighbouring blocks inside one square.

### What was built

`depth_cloud_node` (dome_nav) in place of `point_cloud_xyz_node`, with two
clouds: every reading for clearing, the filtered readings for marking. The
idea is that the costmap keeps a mark until a ray clears it, so a can marked
while the robot is still stays marked through a turn. **Not yet checked in
the costmap.**

- **"Above the floor" alone was not enough.** The first version required
  only a height over 4 cm in each of the 3 frames, and passed strays in 77%
  of frames in pose 4: a pixel that sees a far wall and reads near for one
  frame. Requiring the whole marking band in every frame gives 24%, the same
  as the replay.
- The node's code run on the four captures gives the replay's numbers
  exactly (3%, 96% with the can, 54%, 24%).
- Live in pose 4: both clouds at 10.0 Hz; 12,150 points in the clearing
  cloud, 201 in the marking cloud; near marks in 25% of frames, 5 points at
  most.
- CPU: 10% of one core for the node; dome_vision 23%.

## `dm explore MAP=low3 LOW=1`, 2026-12-13

The first full exploration with the depth marks on, stray-mark filter included.

- **A chair's wheel** was marked in the right place, and the mark cleared when
  it was taken away (user, robot still).
- **The exploration:** 9 of 10 goals, `EXPLORED_DONE`, 4 min 54 s from the first
  goal to the end. The user's verdict: it did very well.
- **Goal #6 got stuck** at (-6.35, 2.18), 1.1 m short, after 102 s. The
  controller found no path 5 times on the way. Cause not looked into.
- **Load just after the run,** robot idle, everything still up: Nav2's container
  63 % of one core, `dome_vision` 23 %, `depth_cloud` 14 % (`ps` averages since
  start). Load average 2.8 to 3.4 on 4 cores, 49 °C.
- **Not recorded:** whether any mark appeared on empty floor.

## Goals sent by hand in the same session, recorded, 2026-12-13 10:54

Bag: `~/.dome/bags/stuck1` (93 s). The user sent three goals from RViz after
`low3` had got stuck on open floor at goal #6. The goals were in `odom`, so they
were not at goal #6's spot.

**False marks, with the user's word that nothing stood there.** Blocked cells on
floor that the slam map calls open, 17 to 22 patches at any moment, most of
them 1 or 2 cells. Each also rules out 17 cm around it.

- **Left behind:** for example odom (-7.95, 2.98), last seen by the camera at
  10:54:45 and still blocked at 10:55:25, 0.4 m from the robot. Many others were
  never seen again during the recording.
- **Seen too close:** odom (-7.37, 3.33) and (-7.27, 3.33), in about 180 clouds,
  0.40 m ahead of `base_link`, which is 0.27 m from the camera. *Unverified:*
  that is nearer than the OAK-D's stereo can measure.

**Effect on the third goal** (10:55:24): it lay in the no-go area around such
marks, and the controller asked for only 2 to 5 cm/s.

**A second fault, at the same time:** for 3.5 s from 10:55:25.8 Nav2 had no new
`odom` transform and aborted with "Unable to transform goal pose into costmap
frame". The EKF was fine: the recorder got every transform within 0.15 s, and
the EKF logged no late update. So this is not dome2 I02.

- Two of the Nav2 container's UDP sockets had dropped 175 packets; the whole Pi
  41,092 since boot. The receive buffers are at Linux's default, 208 KB.
- *Theory, unverified:* the 10 Hz depth clouds overflow the buffer, and a lost
  transform holds up the ones after it until Fast DDS sends it again.
- The worst earlier case, 36 late transforms, was on 2026-12-12 at 09:40, when
  Nav2 still used shared memory. The I36 fix is not the only cause, but may add
  to it.

**What this cannot show:** whether false marks also stopped goal #6. The local
costmap was not recorded then.


**`scratchpad/tf37/patch_filter/`, named below, is only on the Pi** (gitignored: it
holds camera pictures from inside the house).

## TF37.2 — the patch-size rule, 2026-12-13

Tried on the bag `stuck1`, then built into `depth_cloud_node`. Scripts and
pictures: `scratchpad/tf37/patch_filter/`.

**The rule:** group the steady readings on 5 cm floor squares, and drop a group
that shows the camera less than 25 cm² of surface.

"False" here means blocked floor that the slam map calls open, with no lidar
hit within 15 cm. Clearing is taken as it was recorded.

| Filter | False costmap cells removed, of those the bag explains | Depth sightings at lidar hits kept |
|---|---|---|
| Ignore readings under 30 cm | 5% | 100% |
| That, and drop lone cells | 21% | 99.6% |
| Drop patches under 25 cm² | 78% | 98.4% |

- **Adding the 30 cm limit to the patch rule changed nothing,** so it was not built.
- **The built code on the same marks:** 98.1% of sightings at lidar hits kept,
  and 77% of the false costmap cells removed (`built_costmap.py`). Median 0.6 ms
  a cloud.
- **69% of the false cells were there when recording began.** The bag can't
  show what made them. Marks that never clear are the larger problem, and need
  a bag with `depth_points`.

**Not settled:**

- **Spot B,** odom (-6.55, 3.17), from 10:55:06: seen in nearly every cloud, and
  only partly removed. The user does not remember whether anything stood there.
- **Small real things.** The can of 2026-12-11 works out to about 76 cm². A bare
  chair wheel may be near the limit. The bag has no known low object.
- **Turning.** The three-frame rule already leaves few of a can's readings in a
  turn, and this rule can drop those.

## TF37.2 — bag `truth1`, known objects, 2026-12-13 17:48

A can and a desk chair in front of the robot, two turns in place, then the can
taken away (between 17:52:22 and 17:52:36). The colour pictures in the bag show
what was there. The node ran with the 25 cm² rule; replaying the node's
functions on the recorded depth gives the published marks in all 2,620 clouds. Scripts
and pictures: `scratchpad/tf37/patch_filter/truth1/`.

### 25 cm² is too strict

Share of frames in which a patch at the object passes, by limit:

| | 5 cm² | 10 cm² | 15 cm² | 25 cm² |
|---|---|---|---|---|
| Can 73 cm from the lens, robot still (59 cm²) | 100% | 100% | 100% | 100% |
| Can, first turn (37 frames) | 92% | 92% | 46% | **0%** |
| Can, second turn (33 frames) | 97% | 85% | 64% | 61% |
| Something 4 to 11 cm high at the picture's right edge, probably the can half in view | 100% | 100% | 24% | **0%** |

On `stuck1` the smaller limits remove less: 47%, 50% and 64% of the false cells
the bag explains, against 78% (the prototype's figure) at 25 cm².

### Why old marks never clear

The clearing source drops every reading higher than 30 cm (`depth_clear`,
`max_obstacle_height: 0.3`). A ray that rises past a mark 20 to 30 cm up usually
ends above that, so it never clears the mark.

- **Voxels not being marked, robot still, with the camera seeing through them to
  something above 30 cm:** 96% of 342 sightings were still marked a second
  later. 319 of the 342 are in the 25 to 30 cm layer. Marks that stay are counted
  many times, so this is not the share of all marks that stay.
- **The can's own marks cleared when it was taken away. The marks 20 to 30 cm
  above it,** probably from the hand, stayed, most of them until the recording ended.

### Both changes, replayed through Nav2's costmap

`truth1` played through `depth_cloud_node` and `nav2_costmap_2d`, cut off from
the robot (`truth1/run.sh`). Patch limit, then how high a reading may be and still clear:

| | none, 0.3 m | 25 cm², 0.3 m | 10 cm², 0.3 m (2 runs) | **10 cm², 2.0 m** (2 runs) |
|---|---|---|---|---|
| Can in the costmap after the first turn | yes | **no** | no, yes | yes, yes |
| Cells with marks 20 to 30 cm up at the can's place, about 30 s after it went | 5 | 3 | 2, 4 | 0, 0 |
| Blocked cells over 12 cm from any lidar hit, mean | 24 | 14 | 16, 17 | 16, 16 |
| `nav2_costmap_2d`, share of one core | 6% | 6% | 7%, not noted | 6%, not noted |

- **Settled on 10 cm² and 2.0 m.** `min_patch_area_cm2` and `depth_clear`'s
  `max_obstacle_height`. Picture: `truth1/replay-compare.png`.
- **The 2.0 m limit leaves about 31 fewer blocked cells** (376 to 345), in both
  pairs of runs. Most were 20 to 30 cm up, beside cells that stay blocked. Only
  the can's old place opened floor in both runs (one other cell did in one run).
- **Old marks out of the camera's view stay,** and are most of what is left. No
  clearing setting can remove them.
- **Replays differ.** One 10 cm², 0.3 m run lost the can during the turn and its
  repeat did not, so two runs are little evidence for the can surviving a turn.
- **Not tried on the robot.**

## `dm explore MAP=low5 LOW=1`, 10 cm² and 2.0 m, 2026-12-13 18:33

Bag `~/.dome/bags/low5`; scripts and pictures in `patch_filter/low5/`. Outcome
`EXPLORED_DONE`. The master stop was left on for the first minute (user), so
goals 1 and 2 don't count, and goal 3 aborted on a late transform as it came off.
After that: 12 of 13 goals reached.

- **The can, lying on its side, was not marked when it mattered.** At 18:38:45 it
  was about 0.7 m from the camera while the robot turned, and neither the
  published marks nor the costmap had it. Only its top
  2 cm or so is above the 4 cm limit. The three-frame rule dropped most of its
  readings and the 10 cm² rule the rest (`can3.png`).
- **A rug's edge made a false mark:** a line 4 to 5 cm high, about 16 cm², at
  18:39:32 and after, on the planned path (`patch.png`). The floor beyond the
  near rug also read up to 2 cm high.
- **Goal 16 was not lost to depth marks at first.** A door that was open at 18:35:41
  was shut by 18:39:10 (`zoom.png`). Slam closed the opening, and the planner then
  went through unmapped space outside the room (`glob.png`). The robot slowed at
  18:39:24, before the rug mark appeared.

## TF37.2 — a steadiness rule that follows the robot, offline, 2026-12-13

Prototype only; the node is unchanged. Instead of "the same pixel 3 frames in a
row", a reading counts when each of the previous 4 frames had a reading within
3 cm of the same place in `odom`. The 10 cm² patch rule still follows. Run on the raw
depth in `truth1` and `low5` (`stuck1` has no raw depth). Scripts and pictures:
`scratchpad/tf37/patch_filter/follow/`.

| | Now (pixel, 3 frames) | Follow, 5 frames, 3 cm | Follow, 5 frames, 5 cm |
|---|---|---|---|
| `low5`: can on its side, robot turning (17 frames) | **0** | **12** | 12 |
| `truth1`: can, first turn (37 frames) | 34 | 32 | 32 |
| `truth1`: can, second turn (35 frames) | 28 | 31 | 31 |
| `low5`: floor cells marked falsely, whole run | 309 | **70** | 124 |
| `truth1`: the same | 40 | 15 | 24 |
| `low5`: rug edge marked (190 frames) | 99 | 54 | 117 |
| `low5`: cells with a lidar hit that were also marked by depth | 71% | 44% | 57% |

- **"False"** means free on the final slam map and over 15 cm from any wall, lidar
  hit or known can. A real low object that the lidar misses would be counted too.
- **The cost is fewer depth marks on real things.** These are cells the lidar marks
  anyway; the loss on low objects other than the can was not measured.
- A tolerance growing with distance, and 4 frames of 5, kept more real cells
  and let more false ones through.
- **The first mark comes 0.4 s after a thing is seen,** against 0.2 s now.
- **Time for the matching on the Pi:** 7.5 ms a frame median, 23 ms at the 95th
  percentile; frames come every 100 ms.
- The settings were chosen on the same two bags they are scored on.

### Built into `depth_cloud_node` and replayed through Nav2's costmap

5 frames, 3 cm, 10 cm². The node's functions match the prototype on all 7,043
images. `low5` is compared with the costmap recorded live on the old rule, `truth1`
with the earlier replays.

| | Old | New |
|---|---|---|
| `low5`: can on its side, second pass | never blocked | blocked from 18:38:46 on |
| `low5`: can on its side, first pass | blocked from 18:36:40 | from 18:36:35 |
| `low5`: false blocked cells, mean | 1.8 | 0.2 |
| `low5`: moments with any false cell | 35% | 5% |
| `truth1`: can kept through the first turn, cleared when taken away | yes | yes |
| `low5`: rug edge, 12 moments from 18:39:30 | blocked in 6 | in 5 |
| Depth node, share of one core | 11 to 13% | 28 to 31% |

- **Fewer marks on real things:** 440 blocked cells on average became 347. Most
  of the missing ones are beside cells still blocked. About 20 a moment are over
  7.5 cm (other places) or 15 cm (places the lidar hit at some time) from any. What
  those are was not looked into; map (6.0, -1.5) and (-0.75, -3.25) have the most.
- **A blocking pose lookup with a second thread took 69% of a core.** The node now
  holds the newest image and checks for its pose every 20 ms.
- **Images that got no marks for want of a pose:** a few, 2 warnings in `truth1`
  and 1 in `low5` (warnings are at most one every 5 s).
- One replay each. Not yet run on the robot.

### Next robot run, `low6` (written 2026-12-13, not run)

A can on its side in the open and one or two other things over 5 cm high, places
noted. Leave the doors as they are. The robot can still run into something low.

```bash
# pi, terminal 1
cd ~/ros2_ws/src/dome2
dm explore MAP=low6 LOW=1
```

```bash
# pi, terminal 2
source ~/ros2_ws/install/setup.bash
ros2 bag record -s mcap -o ~/.dome/bags/low6 --topics /oak/depth_small /oak/depth_small/camera_info /oak/image/compressed /dome_nav/depth_marks /local_costmap/costmap /local_costmap/voxel_grid /global_costmap/costmap /scan /map /odom /tf /tf_static /plan /cmd_vel_nav /cmd_vel_nav2 /cmd_vel /collision_monitor_state /behavior_tree_log /explore/status /explore/markers /dome_nav/events /rosout
```

Release the master stop, then (the robot moves):

```bash
# pi, terminal 3
cd ~/ros2_ws/src/dome2
dm explore-start
```

When it is done: Ctrl-C in terminal 2, then in terminal 1. To find out: did it go
round each object, where did it get stuck, did it touch anything.

### Runs `low6` and `low7` (2026-12-14, on the robot)

Both with the rebuilt depth filter and `LOW=1`. `low6` had no low test objects, so
it says nothing about avoiding them. It grazed a post the lidar could see (I39).

**`low7`: both low objects were marked, and the robot touched neither** (user). It
reached 8 of 9 goals in 198 s.

| Object | Map position | Height measured | Gap to the robot's side |
|---|---|---|---|
| Can, upright | (-2.0, 1.0) | 12 cm | about 15 cm |
| Blue block | (-1.0, 1.0) | 6 cm | about 3 cm at 13:04:38; "came close" (user) |

- **Position:** the two are 1.0 m apart on the floor (user), 1.04 and 0.99 m by the
  marks on two passes. Each object came out in the same place to within 9 cm.
- **Depth against lidar** at the lidar's height: within about 2% from 0.5 to 2 m,
  4% short from 2 to 3 m.
- **One probable false mark** at (-0.6, -0.2), beside a column's base, on bare carpet.
  It had cleared when the robot passed.
- **Not tested:** a can on its side, the rug edge.
- The gap at the block is tight because `robot_radius` (0.17 m) leaves 1 cm round
  the body. Same margin as in I39.

Bags: `~/.dome/bags/low6`, `~/.dome/bags/low7`.

### Stopper replay, now for F56 (2026-12-14)

`scratchpad/tf37/stopper/stopsim.py` replays `/dome_nav/depth_marks` against the
speed commands the robot was given, as Nav2's `approach` action would. 6 points
needed. "Memory" keeps marks for 3 s in the `odom` frame. Frames are camera frames,
10 a second; `low7` has 1840 and `low6` 1529.

| Marks | Look-ahead | Circle | `low7` frames acting | `low6` frames acting |
|---|---|---|---|---|
| live | 0.6 or 1.0 s | 0.14 or 0.17 m | 0 | 0 |
| live | 1.5 s | 0.14 or 0.17 m | 0 | 1 |
| memory | 0.6 s | 0.17 m | 0 | 29, in 2 places |
| memory | 1.0 s | 0.17 m | 0 | 35, in 2 places |
| memory | 1.5 s | 0.17 m | 2, in 1 place | 42, in 2 places |

- The two places in `low6`: the post (I39) from 12:40:02.1, and a false one from
  12:37:39.2 for 17 frames, where the robot then drove over the marked spot.
- Nearest mark ahead of the robot's centre: 0.36 m in `low7`, 0.30 m in `low6`.
- The replay cannot show the robot slowing: it follows the path that was driven.
