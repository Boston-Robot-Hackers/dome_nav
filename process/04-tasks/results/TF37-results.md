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
