# TF54 results

Measured on the robot, 2026-12-11. Scripts, frames and pictures are in
`/tmp/claude-1000/s/267120582922/scratchpad/tf54/` (outside the repo).

## TF54.0 — Capture a set of floor images

**Colour topic (read from `ros2 topic info -v`, a frame and camera_info):**

- `/oak/image_compressed`, `sensor_msgs/msg/CompressedImage`, JPEG,
  frame `camera_link`, best effort / keep last 1 / volatile.
- **512x512**, BGR once decoded. Measured 10.04 Hz over 24 s, mean
  33 kB a message.
- `/oak/camera_info`: 512x512, fx 650.97, fy 650.98, cx 257.46, cy 255.58,
  no distortion (all zeros).
- A subscriber must use best effort (`qos_profile_sensor_data`).

**Cost of subscribing (percent of one core, `top`, 3 samples 4 s apart):**

- dome_vision (pid 10035) before the subscriber: 18.4, 18.5, 18.5.
- dome_vision with one subscriber: 26.5 to 27.2, so **about +8**.
- The subscriber itself, decoding every frame with `cv2.imdecode`: 6.0 to
  6.2.
- Total about 14 points of one core for the colour image. Depth was already
  being subscribed by another session, so the baseline may include its cost
  (unverified).

**Capture script:** `/tmp/claude-1000/s/267120582922/scratchpad/tf54/capture.py`. One command per scene:

```
python3 /tmp/claude-1000/s/267120582922/scratchpad/tf54/capture.py SCENE_NAME 6 "what is in it and where"
```

It saves `frames/SCENE_NAME_0.png` ... and `SCENE_NAME.txt` (time and note).
Needs the ROS environment sourced. Frames are at least 0.5 s apart.

**Frames captured (one scene, `now_scene`):**

- Note: carpet floor (grey, speckled), a Diet Coke can standing about 1 m
  ahead, a white column and shelves behind it. Robot still. Taken
  15:43 local.
- `/tmp/claude-1000/s/267120582922/scratchpad/tf54/frames/now_scene_0.png` to `now_scene_5.png` (6 frames), note in
  `/tmp/claude-1000/s/267120582922/scratchpad/tf54/frames/now_scene.txt`.

**Scenes still needed** (the user sets each up; the robot stays still):

- Bare floor, a second room, and a second kind of light (the one scene is
  carpet only; the task also says bare hard floor).
- A sock, 0.6 to 0.8 m ahead.
- A cable straight across the path, and one coiled.
- A threshold strip.
- A carpet or mat edge, square-on and at an angle.
- A sun patch or hard shadow, and a shiny spot if there is one.
- **An object inside the zone.** The can is at the far limit and almost
  outside it (see TF54.1), so it does not test anything. Any test object
  should be at 0.5 to 0.9 m.

## TF54.1 — Try the comparison by hand

**Floor region.** From height 0.145 m, pitch 4.0 degrees down, camera 0.13 m
ahead of `base_link` and the intrinsics above: the near edge is image row
511 (0.435 m from `base_link`, which agrees with the 0.44 m in notes.md),
1 m ahead is **row 317**. The floor zone is rows 317 to 511, about 38 percent
of the picture.

**Method tried** (`/tmp/claude-1000/s/267120582922/scratchpad/tf54/try1.py`): 16x16 pixel blocks in that zone; each block
described by mean L, a, b and mean gradient strength; a block is marked when
its worst feature is more than 4 spreads from a reference. Two references:

- **A:** the nearest two block rows of the same frame (stand-in for floor the
  robot has driven over).
- **B:** the median of the block's own row (so the change with distance
  cancels).

**Real frames (the six `now_scene` frames).**
Pictures: `/tmp/claude-1000/s/267120582922/scratchpad/tf54/out/now_scene_0_marks.png` and `now_scene_1` to `_5` with the
same name pattern. Each shows the frame, A, B side by side.

- A marks 0 or 1 of 384 blocks a frame; B marks 7 to 10, nearly always the
  same dark patch at the lower left, which is a soft shadow, and one block at
  the right edge.
- **The can is not in the zone**: its base is at row about 315, just above
  the far limit. So these frames show only that a plain carpet is mostly
  accepted. They say nothing about detecting a thing.
- The carpet looked uniform to my eye at this size; whether it holds on wood
  grain, tile joints or a patterned rug is not tested.

**Synthetic check (sensitivity only, not evidence the method works).** I
pasted fake objects into `now_scene_0` (`/tmp/claude-1000/s/267120582922/scratchpad/tf54/synth.py`): a grey-blue 60x30
patch at 0.55 m, a dark 5 px line 300 px wide, and a barely visible +12
brightness patch. Picture: `/tmp/claude-1000/s/267120582922/scratchpad/tf54/out/synthetic_marks.png`.

- A marked the patch and the whole line, and not the faint patch.
- B marked half the patch, and only the line's right end: the line covers
  most of the row, so the row median becomes the line. **A row median fails
  for a cable across the whole path.** Reference B is the wrong design
  unless the row also compares with an outside reference.
- Neither saw the faint patch. A sock close in colour to the carpet would
  likely be missed too (my reading).
- Fake objects have hard edges and flat colour; a real sock has texture, so
  this is easier than the real thing.

**What one scene cannot show**

- Whether a real sock or cable is found, and at what false-mark rate.
- Carpet edge versus cable (a straight edge with a big even region beyond,
  against a thin line): nothing here separates them yet; the step is not
  attempted.
- Sun patches, exposure change, other floors.
- Scoring uses the reference from the same frame; reference update from
  driven floor is not tried.

**For the user.** Questions: what floors does the robot meet (carpet only or
wood and tile too)? And can the scenes above be set up with the robot still?

**Changes to other files that I did not make:** the TF54 status table
should show TF54.0 and TF54.1 as started, not done, until more scenes exist.

## Criterion stated by the user (after TF54.1)

**Free floor is only:** clean hardwood, clean wall-to-wall carpet, or a
boundary between two different areas that are each clean. Anything else is
avoided.

What this changes (my reading, not tested):

- **No reference needed from "floor driven over".** The test is about the
  frame itself: is each region clean, and is each region large? That drops
  references A and B above, and the row-median failure with them.
- **A region counts as clean** when its colour and texture are even across
  it, and it is large (a share of the zone, not a few blocks).
- **A boundary is allowed** only when both sides are clean regions. A thin
  strip between two clean regions, or a small region inside one, is a
  hazard. That separates a cable (thin) from a mat edge (two big areas).
- **A patterned rug or a floor with a dropped item is avoided**, which is
  the safe side. The cost is false stops on any busy floor, so the TF54.1
  question "what floors does the robot meet" decides how often that
  happens.
- **Still not tried:** how to measure "even" on wood grain and tile joints
  (texture there is regular, not clean in the plain sense). Needs those
  scenes captured.

## TF54.0 — scenes captured with the user (2026-12-11, later)

All with the robot still, 6 frames each (`_0.png` to `_5.png`), in `/tmp/claude-1000/s/267120582922/scratchpad/tf54/frames/`.
Each has a `.txt` note beside it. Judged by looking at frame 0.

- `now_scene`: carpet, soda can at the far limit (about row 315).
- `sock_carpet`: grey sock, lower right, very close, cut off by the image
  edge.
- `cable_straight_carpet`: black cable across the whole image, rows 340
  to 395, slightly curved.
- `cable_coiled_carpet`: cable in loose loops, right side, rows 300 to
  490, plug visible, close to the can.
- `bare_carpet_empty`: clean carpet, nothing on it (the clean control).
- `mat_edge_square`: patterned teal and cream trellis rug on grey carpet,
  edge across the path at rows 300 to 335 (further than 0.5 m, about 0.75 to
  1 m).
- `mat_edge_angled`: the same rug, far edge at rows 300 to 330, near edge
  diagonal from row 490 to row 400, carpet visible beyond it lower right.
- `threshold_strip`: pale grey flat strip (kind unstated), diagonal, rows
  460 to 405; a small stray flat object at far left, row 275.
- `shiny_spot`: crumpled foil or plastic bag, large, lower middle and
  right, from row 280 down.
- `sun_patch` and `sun_patch_b`: **no patch visible**; plain carpet in
  slightly different light. No real sun patch or hard shadow yet.
- `other_room_empty`: **same room**, same column and carpet, but dark
  (low light). Useful as a low-light control, not a second room.

**Skipped by the user:** all hardwood scenes. There is no hard floor in the
data, so the "clean hardwood" half of the criterion cannot be tried.

**Not captured:** sun patch or hard shadow, a second room, a plain
single-colour mat (the only rug is patterned), a sock at 0.5 to 0.9 m (this
one is nearer).

## TF54.1 — Region-based "clean floor" trial (user's criterion)

Script `/tmp/claude-1000/s/267120582922/scratchpad/tf54/region.py`; counts in `/tmp/claude-1000/s/267120582922/scratchpad/tf54/region_counts.txt`; parameter grid
in `/tmp/claude-1000/s/267120582922/scratchpad/tf54/grid.py`. Frame 0 of each scene only; no robot motion.

**The rule as coded** (the user's criterion, nothing added):

- Floor zone rows 317 to 511, cut into 8x8 pixel blocks (1536 blocks).
- Neighbouring blocks are joined if alike in Lab colour and texture.
- A joined region of at least 4 percent of the zone is a *clean region*.
- A block outside any clean region is **allowed** only if two clean
  regions that differ from each other lie within 3 blocks of it (a
  boundary). Otherwise it is **marked**.

**Tuning, stated plainly.** The first thresholds marked 30 to 222 blocks on
empty carpet. I picked colour step 10, colour (a,b) step 4, texture ratio 3
from a grid of 18 combinations (`grid.py`) by looking at counts on four
empty-carpet frames **and** five object frames, so the object frames
influenced the choice. Nothing was tuned on the rug.

**Pictures** (left: original, right: result; **red = marked, blue =
boundary allowed**, green line = far limit), one per scene, in
`/tmp/claude-1000/s/267120582922/scratchpad/tf54/out2/`: `now_scene_region.png`, `sock_carpet_region.png`,
`cable_straight_carpet_region.png`, `cable_coiled_carpet_region.png`,
`bare_carpet_empty_region.png`, `mat_edge_square_region.png`,
`mat_edge_angled_region.png`, `threshold_strip_region.png`,
`shiny_spot_region.png`, `sun_patch_region.png`,
`sun_patch_b_region.png`, `other_room_empty_region.png`.

### Table (counts measured; "right?" is my reading of the pictures)

| Scene | Should be marked | Marked / allowed (of 1536) | Right? |
|---|---|---|---|
| bare_carpet_empty (normal light) | nothing | 5 / 0 | Yes, 5 stray blocks |
| sun_patch_b (carpet, a little brighter, my reading) | nothing | 3 / 0 | Yes |
| sun_patch (carpet, normal; no patch visible) | nothing | 11 / 0 | Yes, 11 stray blocks |
| other_room_empty (low light, same room) | nothing | 43 / 0 | **No**: a speckle of marks along the nearest rows (about 40 blocks) |
| now_scene (can at the far limit) | nothing in the zone | 7 / 0 | Yes; the can's base is at the line, not tested |
| cable_straight_carpet | the cable | 152 / 0 | **Yes**: the whole cable is marked, a margin of red either side of it, and a few stray blocks elsewhere |
| cable_coiled_carpet | the cable | 239 / 20 | **Partly**: loops marked, but the wide red area at the right also covers carpet between the loops, and a few blocks at the plug are allowed (blue) |
| sock_carpet | the sock | 123 / 131 | **Partly**: the sock's rim is **allowed** as a boundary (blue); the sock's smooth top, lower right, is marked. A sock with a clean edge reads as a carpet edge. |
| threshold_strip | the strip | 45 / 84 | **No**: most of the strip is **allowed** (blue), only its right end is marked. The carpet above and below it differs enough in the picture (near floor darker) to count as "two different clean areas". |
| shiny_spot (foil bag) | the bag | 309 / 94 | **Partly**: most of the bag is marked; parts of its lower edge are allowed. |
| mat_edge_square (trellis rug) | see below | 568 / 72 | see below |
| mat_edge_angled (trellis rug) | see below | 366 / 155 | see below |

### The trellis rug, as its own finding

The rug is **mostly marked**: 568 of 1536 blocks (37 percent) square-on,
366 (24 percent) at an angle. What the rule as stated does with it:

- The cream lines between the teal cells are marked (thin line, teal on
  both sides), as are some whole cells where the texture changes.
- Some cell interiors are accepted as clean, and the near border at the
  angle is allowed as a boundary (blue).
- It does not mark the rug as a whole: the pattern is only partly seen as
  unclean.

**What this means for the rule** (my reading): a patterned rug is not
"clean" by the user's definition, and the rule does treat it as a hazard
over a quarter to a third of the zone. If the robot drives on that rug,
Nav2 will see it as partly blocked. Whether that is wanted is the user's
decision; I did not tune to change it.

### What the pictures say

- **Works as stated:** empty carpet in normal light (3 to 11 stray blocks)
  and a cable across the whole path are handled.
- **Fails:** low light marks about 40 blocks on empty carpet. A thin strip
  is allowed as a boundary. A sock with a clean rim is allowed at the rim.
- **Cause (my reading, not tested):** "two clean regions that differ" is
  judged from colour alone, and the carpet changes colour with distance
  and lighting by about as much as the strip or sock does. The rule has
  no way to tell a boundary from a thin object whose sides differ.
- All of this is from **one frame per scene**; the six frames of each
  were not scored.

### What cannot be concluded

- Nothing about hardwood or tile (none captured).
- Nothing about a sun patch or hard shadow (none captured; the frames
  called sun_patch show none).
- Nothing about a plain mat, so no clean "two clean areas" boundary was
  tested; the only boundary tested is the busy rug.
- One room, one carpet, one lamp state each. Whether the carpet generalises
  to other carpets is unknown.
- A sock further than 0.45 m, and anything between 0.5 and 0.9 m on a
  clean background other than these objects.
- Cost on the Pi was not measured for this script.

TF54.2 (the decision) is the user's; stopping here.

## TF54.1 — User's answers, and a second pass

**Answers given by the user:**

- A patterned rug being partly blocked is **acceptable**.
- A thin strip with the same floor on both sides is **always a hazard**.

**Change made** (`/tmp/claude-1000/s/267120582922/scratchpad/tf54/region_v3.py`, pictures in `/tmp/claude-1000/s/267120582922/scratchpad/tf54/out4/`, counts in
`/tmp/claude-1000/s/267120582922/scratchpad/tf54/region_v3_counts.txt`): a region only counts as clean if it is at least
about 5 blocks (40 px) thick somewhere, not just large. Before, a thin strip
was itself a large region, and its edge with the carpet read as a boundary.
(An intermediate version that judged "differ" by local colour, in
`region_v2.py`, changed little and is not used.)

| Scene | Marked / allowed, first pass | Marked / allowed, with thickness |
|---|---|---|
| threshold_strip | 45 / 84 | **237 / 16** |
| cable_straight_carpet | 152 / 0 | 138 / 14 |
| cable_coiled_carpet | 239 / 20 | 186 / 73 |
| sock_carpet | 123 / 131 | 143 / 111 |
| shiny_spot | 309 / 94 | 373 / 95 |
| mat_edge_square | 568 / 72 | 726 / 31 |
| mat_edge_angled | 366 / 155 | 602 / 65 |
| bare_carpet_empty, sun_patch, sun_patch_b, now_scene | 5, 11, 3, 7 | unchanged |
| other_room_empty (low light) | 43 / 0 | 43 / 0 (unchanged) |

What the pictures show (measured counts, my reading of the pictures; I
looked at the strip picture `/tmp/claude-1000/s/267120582922/scratchpad/tf54/out4/threshold_strip_region.png` only):

- **The strip is now marked** along its whole length, with a few blue
  blocks left.
- **The rug is marked over 47 percent (square-on) and 39 percent (angled) of
  the zone**, up from 37 and 24, because cells that were clean regions are
  now thin enough to fail. The user accepted partial blocking; about half
  is more than "partly" and should be looked at before deciding.
- **Not fixed:** the sock's rim is still allowed (111 blocks): it is thick
  enough to count as a clean region, so its edge reads as a carpet edge.
  A sock and a mat edge look the same to this rule. Low light is also
  unchanged (43 false marks).
- **Cable straight:** 14 blocks are now allowed along it, from the
  thickness change (cable plus carpet within the window); it is still
  marked along its length.
- The coiled cable, sock and bag pictures were **not** re-read for this
  pass; only their counts are listed.

Not concluded, same as before: no hardwood, no tile, no sun patch, no
plain mat, one room. This pass is more evidence on carpet only.

## TF54.1 — Driven runs (user drove; robot moved only by the user)

Recorder `/tmp/claude-1000/s/267120582922/scratchpad/tf54/record.py` (subscribes only, saves the camera's JPEG bytes
every 0.5 s). Frames in `/tmp/claude-1000/s/267120582922/scratchpad/tf54/drive/run1` to `run5`. Scored with
`region_v3.py` through `/tmp/claude-1000/s/267120582922/scratchpad/tf54/batch.py`; counts in `/tmp/claude-1000/s/267120582922/scratchpad/tf54/batch_counts.txt`.
Pictures, one sheet per run (12 frames spread evenly through the run, each
frame's marked share printed on it): `/tmp/claude-1000/s/267120582922/scratchpad/tf54/out5/run1_sheet.png` to
`run5_sheet.png`. Per-frame marked shares: `/tmp/claude-1000/s/267120582922/scratchpad/tf54/out5/runN_frac.npy`.

The user's description of each run: run1 a corner with cables; run2 the
corner of a flat plastic mat; run3 a power strip; run4 a shoe; run5 chair
pedestal wheels.

| Run | Frames | Median marked share | 90th percentile | Max |
|---|---|---|---|---|
| run1 | 66 | 1.1 percent | 16.6 | 27.9 |
| run2 | 55 | 0.8 | 5.0 | 6.3 |
| run3 | 80 | 5.3 | 24.1 | 58.1 |
| run4 | 23 | 4.2 | 9.1 | 11.6 |
| run5 | 70 | 3.1 | 10.2 | 20.6 |

(Measured. These include frames with real hazards, so they are not false
rates.)

**False-mark test on clean carpet (measured).** I took the run1 frames I
read as plain carpet from the sheet (frames 0 to 7 and 25 to 65, 49 frames)
and the run2 floor-only frames (0 to 7 and 36 to 54, 27 frames). Share
marked: run1 mean 1.4 percent, median 1.0, 95th percentile 4.0, max 10.0;
3 of 49 above 5 percent. Run2: mean 1.2, max 5.1. These frames were chosen
by my reading of the pictures. They show scattered single blocks, and the
darkest one, run1 index 41 area, is a motion-blurred frame still at 1 percent.

**What the sheets show (my reading; only the 12 frames per run were
looked at, not all 294):**

- **run1, cables at a corner:** the cables and the cable-and-plug mass at
  the guitar stand are marked, with some blue edges. Marks are on the
  cables themselves; a red patch on the floor beside them is carpet.
- **run2, plastic mat corner:** the clear mat edge produces almost no
  marks (0 to 4 percent) in frames 0 to 9, so a flat clear mat is treated
  as a harmless boundary or invisible. Frames 19 to 34 look at a wall and
  baseboard from close; the zone then contains wall, and the baseboard
  edge reads as a blue boundary with a few red blocks. That is not floor,
  and the rule has no notion of it.
- **run3, power strip:** the strip and the cables around it are marked
  heavily (20 to 23 percent in the frames with it), with blue edges. The
  shoe is marked on its body with a blue outline (edge allowed, inside
  red). A chair leg's foot is marked. The sheet shows the same flat
  plastic mat as run2 at frame 35.
- **run4, shoe:** the shoe is marked in every frame (about 2 to 10
  percent of the zone), with a blue outline and red inside. The mark follows
  the shoe's dark sole and laces, so a shoe is a hazard in this test.
- **run5, chair pedestal wheels:** the wheels and the lower parts of the
  chair legs are marked, with blue outlines. The flat plastic mat covers the
  lower part of the image here; it is unmarked, as in run2.
- **Large non-floor in the zone:** a baseboard, a wall, a cardboard box
  and a heater all fall in the zone at times. They are marked partly or not
  at all, depending on colour.

**What this adds** (my reading, not conclusive):

- Objects that are dark, textured or irregular (cables, power strip,
  shoe, wheels) are marked reliably on this carpet.
- Clean carpet gives about 1 percent of the zone marked, with a few frames
  above 5 percent.
- A flat clear plastic mat is not marked.
- Still not tried: hardwood, tile, sun patch, a plain mat of a different
  colour, and a sock-like smooth object with a clean edge (the sock scene
  is still allowed at its rim).
- Motion blur did not visibly raise the marks in the frames I saw.
- **Never checked:** whether a mark would appear for a real stop. I have
  not measured how many frames in a row a hazard stays marked, or how
  stable a mark is as the robot approaches.

## TF54.1 — Why the shoe was not all red, and a span rule

**Finding (measured on run4 frame 4):** the shoe's dark body was itself
accepted as a *clean region* (449 blocks, mean lightness about 39, rows 317
to 429, columns 0 to 320), beside the carpet region (987 blocks, lightness
about 107). The rule asks only whether a region is large, even and thick, so
a big dark smooth object passes, and its edge against the carpet reads as a
boundary (blue). Only laces, sole and highlights, which break into small
pieces, stayed red. A sock and a thick pale strip fail the same way.

**Change tried** (`/tmp/claude-1000/s/267120582922/scratchpad/tf54/region_v5.py`; v4 with span 0.7 is `region_v4.py`): a
clean region must also **span at least 40 percent of the image width**
(a carpet edge crosses the view; a shoe does not). Scene pictures in
`/tmp/claude-1000/s/267120582922/scratchpad/tf54/out8/`, run sheets in `/tmp/claude-1000/s/267120582922/scratchpad/tf54/out9/`, counts in `region_v5_counts.txt` and
`batch_v5_counts.txt`.

| Scene | Marked / allowed before (thickness only) | With span 0.4 |
|---|---|---|
| sock_carpet | 143 / 111 | **419 / 0** |
| shiny_spot (foil bag) | 373 / 95 | **620 / 0** |
| cable_coiled_carpet | 186 / 73 | **503 / 0** |
| cable_straight_carpet | 138 / 14 | 138 / 14 |
| threshold_strip | 237 / 16 | 237 / 16 |
| mat_edge_square (trellis rug) | 726 / 31 | **1086 / 10 (71 percent)** |
| mat_edge_angled (trellis rug) | 602 / 65 | **848 / 46 (55 percent)** |
| bare carpet, brighter, normal, low light | 5, 3, 11, 43 | unchanged |

Driven runs, marked share of zone (median / 90th percentile / max), thickness
only then span 0.4:

- run1: 1.1 / 16.6 / 27.9 then 1.1 / 18.7 / 49.1
- run2: 0.8 / 5.0 / 6.3 then 0.8 / 8.1 / 20.8
- run3: 5.3 / 24.1 / 58.1 then 11.4 / 47.8 / 80.6
- run4: 4.2 / 9.1 / 11.6 then 8.6 / 23.7 / 34.5
- run5: 3.1 / 10.2 / 20.6 then 5.0 / 45.7 / 54.0

**Reading of the pictures** (scene pictures for the sock and the rug, and the
run4 sheet were looked at; other counts not):

- **The sock is now solidly red**, and the bag and coiled cable too. The
  shoe in run4 is red over more of its body, but not all of it: its
  outline is still partly blue in some frames.
- **The cost is large:** the rug is now 55 to 71 percent marked, and
  runs 3 and 5 reach 48 and 46 percent at the 90th percentile. The rule
  cannot tell a big object from a floor patch, only from its width.
- **A span of 0.7 was worse:** it marked the whole zone in frames where the
  object or the changed floor leaves no region wide enough (run4 90th
  percentile 100 percent), so it was dropped.
- **Clean carpet** is unchanged at 3 to 11 blocks.

**Where this leaves the method (my reading):** span trades one failure for
another. The user accepted a partly blocked rug; 71 percent is likely not
"partly". A mat of a different colour, a different carpet in the next room,
or a plain floor with a hard edge will be marked heavily until a floor model
(colour near the robot, from floor it has driven on) or depth is used. That
is TF54.2's question.

## TF54.1 — Do marks persist from frame to frame?

Scripts: `/tmp/claude-1000/s/267120582922/scratchpad/tf54/persist_masks.py` (mark masks per frame, in `/tmp/claude-1000/s/267120582922/scratchpad/tf54/masks/`),
`/tmp/claude-1000/s/267120582922/scratchpad/tf54/persist.py` (all transitions), `/tmp/claude-1000/s/267120582922/scratchpad/tf54/persist_moving.py` (moving
transitions only; the one reported below). Offline on runs 1 to 5, both
versions of the rule: **v3** (thickness only, before span) and **v5** (span
0.4). Frames are 0.6 s apart (measured; I had said 0.5).

**How I matched marks between frames.** There is no odometry, so I did not
compute floor positions. A mark at a block in frame t "persists" if frame
t+1 has a mark in a window around that block:

- **same:** the same block.
- **near:** up to 1 block up, 3 blocks down (objects slide down the image as
  the robot approaches), 2 blocks left or right. A block is 8 px, about 1.6
  to 5 cm of floor depending on distance (my estimate from the camera
  geometry, not measured).
- **wide:** 4 blocks any way, an upper bound.
- **Cost of the assumption:** the true shift between frames depends on the
  speed, which I do not know. If the robot moved more than about 3 blocks
  in 0.6 s, a real object's marks will fall outside "near" and look like
  they vanished. "Chance" is the share of blocks that would have a mark in
  the window anyway (the density of marks in frame t+1).

**Static periods had to be removed.** My first run counted every transition
and showed 75 percent of isolated clean-carpet marks repeating on the same
block. That was wrong as a measure: run1 frames 31 to 65 are the robot
standing still (mean frame difference in the zone 3.4, which is sensor
noise; moving frames are 8 to 30), so the same marks repeat because the
picture does not change. All numbers below use **moving transitions only**
(frame difference above 6, chosen by me from those values): 31, 48, 53, 20
and 53 of the transitions in runs 1 to 5.

**How I decided what is an object mark.** By size only, not by ground truth:
a connected group of marks of **30 blocks or more** is "object" (this is
the user's description of what was in each run plus my reading of the
sheets); a group of **4 blocks or fewer** is "isolated". Clean carpet is the
frames I read as plain carpet from the sheets: run1 frames 0 to 7 and 25
to 65, run2 frames 0 to 7 and 36 to 54, then restricted to moving
transitions (113 isolated blocks).

### Isolated marks on clean carpet (moving only)

| Window | Isolated marks (blocks) | Have a mark next frame | Chance level |
|---|---|---|---|
| same block | 113 (v3), 112 (v5) | 12 percent, 11 percent | 1 percent |
| near | 113, 112 | 27 percent, 26 percent | 6 percent |
| wide | 113, 112 | 42 percent, 42 percent | 14 percent |

So an isolated stray mark repeats in the same block about 1 time in 9, and
anywhere nearby about 1 time in 4. A rule that needs a mark to repeat in
the next frame before acting would remove most of them (about 75 percent
would not repeat in the nearby window) but not all. This is only 113 blocks
from two runs, so the numbers are rough.

### Object marks (groups of 30 or more blocks, moving only)

Share of object-mark blocks that still have a mark in the next frame
(same / near / wide):

| Run | v3 | v5 |
|---|---|---|
| run1 cables | 44 / 70 / 85 | 53 / 76 / 89 |
| run2 plastic mat, chair wheel, walls | 23 / 40 / 48 | 28 / 43 / 51 |
| run3 power strip, shoe | 33 / 61 / 81 | 58 / 75 / 86 |
| run4 shoe | 25 / 51 / 72 | 42 / 64 / 83 |
| run5 chair wheels | 29 / 55 / 72 | 48 / 67 / 79 |

Unbroken stretches of frames with an object mark (0.6 s each, moving
frames only):

- v3: run1 [20]; run2 [2,2,3,2,2,1,1]; run3 [2,8,16,10,3,1,1,1,1,1]; run4
  [4,1,2,2,1,1]; run5 [1,12,2,12,1,6]
- v5: run1 [20]; run2 [2,3,6,1,2,1,1]; run3 [11,16,15,1,3,1,1,1]; run4
  [4,4,3,5]; run5 [1,12,2,16,6]

My reading: an object's mark mostly follows it for several seconds. Runs 1
and 3 stay marked for 10 to 20 frames (6 to 12 s) while the robot
approaches the cables and power strip. The shoe in run4 holds 3 to 5
frames at a time (2 to 3 s), and run2 is short because its objects are the
chair wheel and walls passing through. About 40 to 60 percent of object-mark
blocks have no mark at the same block in the next frame, so a costmap
source that clears a cell when it is unmarked in one frame would flicker;
persisting a mark over several frames is needed. A mark that depends on
"same block" is not enough.

### Marks the span rule adds (v5 over v3)

20,991 blocks (moving only), measured with the same windows: **58 percent
repeat in the same block next frame, 73 percent nearby** (chance 28 and 43
percent). That is above chance but below the object marks, so the extra
marks are partly persistent: the floor around an object stays marked while
the object is in view, which is what the pictures showed (the coiled cable
and the sock). It is not noise.

### Run 2, the plastic mat corner under the span rule

**Not marked, with or without the span rule.** Frames 0 to 4 show the clear
mat's corner on carpet: marked share 0.0, 0.2, 0.1, 0.3, 0.2 percent in
both versions (identical for frames 0 to 9). From frame 10 on the span rule
adds marks (frame 10: 1.9 percent before, 9.3 percent after; frame 11: 3.9
and 10.9) where the frame is the wall and baseboard, not the mat; baseboard
frames 24 and 29 are 17 and 10 percent under span. So the mat itself is not
the span rule's failure here; walls and baseboards in the zone are. (Picture:
`/tmp/claude-1000/s/267120582922/scratchpad/tf54/out9/run2_sheet.png`.)

### What this does not show

- No speed and no odometry: persistence is measured in image terms.
- Object and isolated groups are by size, not labelled; a 30-block group
  may be carpet around an object.
- One carpet, one house; no hardwood, tile or sun patch.
- Clean-carpet sample is 113 blocks from moving frames, chosen by my reading.
- The nearest-block persistence says nothing about whether a costmap cell
  would be cleared correctly after the object leaves the bottom of the
  image.

TF54.2 is the user's decision; stopping here.

## TF54.1 — run6: hardwood, other floors, wall-to-wall carpet

The user drove from carpet over hardwood and other floors back to
wall-to-wall carpet. 424 frames, recorded 16:27:58 to about 16:31:58 (the
frames are 0.6 s apart), in `/tmp/claude-1000/s/267120582922/scratchpad/tf54/drive/run6/`. Scored with both versions of
the rule (v3 thickness only, v5 span 0.4). Picture: 20 frames spread through
the run, `/tmp/claude-1000/s/267120582922/scratchpad/tf54/out9/run6_sheet.png` (v5 overlay; each tile shows its frame
number and the marked share for v3 and v5). Per-frame shares:
`/tmp/claude-1000/s/267120582922/scratchpad/tf54/masks/run6_f3.npy` and `run6_f5.npy`.

Segments are my reading of the sheet and the share-per-10-frames; the user
gave no times. Mean marked share of the zone (frame numbers inclusive):

| Frames | What I see | v3 mean / max | v5 mean / max |
|---|---|---|---|
| 0 to 34 | grey carpet, cables under a desk | 17.1 / 19.3 | 18.6 / 57.3 |
| 35 to 60 | moving; a blue-grey wall, then a room (floor not clear) | 11.3 / 54.3 | 18.9 / 66.2 |
| 70 to 129 | **hardwood, nothing on it**, walls and doors above | **1.4 / 12.9** | **1.6 / 12.9** |
| 130 to 148 | hardwood at a door with a baseboard | 6.3 / 22.7 | 14.6 / 100 |
| 149 to 175 | patchwork floor of multicoloured squares, hardwood edge | 3.8 / 16.9 | 4.2 / 16.9 |
| 176 to 215 | the patchwork floor with a person's shoes | 16.7 / 44.1 | 30.5 / 78.9 |
| 216 to 235 | hardwood and the edge of the trellis rug | 3.8 / 13.9 | 7.5 / 39.2 |
| 236 to 270 | patterned rug close up | 13.5 / 30.8 | 22.1 / 50.1 |
| 271 to 310 | blurred, a person's leg and a dark object close to the lens | 12.4 / 47.9 | 34.4 / 100 |
| 330 to 423 | wall-to-wall carpet, robot standing still | 0.2 / 0.3 | 0.2 / 0.3 |

**What it shows (my reading of the sheet; counts are measured):**

- **Clean hardwood is accepted:** frames 70 to 129 average 1.4 to 1.6 percent
  marked, and many frames show none (0 percent in frames 66, 89). The
  maximum of 12.9 percent is a frame at a door. This is the "clean
  hardwood" half of the user's criterion, and it holds on this floor.
- **Wall-to-wall carpet at the end is clean:** 0.2 percent, but the robot
  was standing still (frames 330 to 423, frame difference 3.2), so this is
  one view, not 94 independent ones. The grey carpet in the first scene
  also tested clean.
- **The doorway baseboard and the door's bottom edge are marked or allowed**
  (red and blue along the baseboard at frames 130 to 148). That is a wall
  in the zone, not floor; v5 marks more of it than v3 (14.6 against 6.3
  percent, with a frame at 100 percent).
- **The patchwork floor** (a different carpet or rug made of squares of
  mixed colours) is marked over a large share and its edge on hardwood is
  blue (allowed). It is a busy floor, and the rule treats it as the trellis
  rug was treated. **I could not identify tile in these 20 frames**: no
  plain tile floor is visible in the sheet, so tile is still untested.
- **The span rule adds marks again** on patterned and close-up frames
  (e.g. frame 267: 15 percent before, 45 percent after; frame 289: 9 and
  40), and on a blurred or dark view (frame 311 is 0 percent for both,
  because the lens sees a dark object and nothing in the zone).
- **A person's shoes** over the patchwork floor are marked, but the floor
  around is also marked, so it is not separated.

**Cannot be concluded from run6:** tile (not seen), a plain mat of another
colour, a sun patch, clean-floor rates on hardwood beyond one room, and any
frame where the view was blurred or blocked by a person. The hardwood result
is a single stretch of floor with one light.

TF54.2 remains the user's decision; stopping here.

## TF54.1 — Live on the robot, and the user's verdict

The user drove the robot on 2026-12-11 with the rule running live, watching
the overlay in RViz. **Verdict: worth proceeding.**

**Method:** `region_v5.py` (thickness, and a span of 40 percent of the
width), with block averaging sped up in `fastblocks.py`. It took about 50 ms
of CPU a frame at 3.4 frames a second, so about 17 percent of one core.

**Far limit:** the user asked for a closer one. `floor_grid_node.py` now
takes it as its third argument, `max_m`, default 0.7 (it was 1.0). The
accepted range is 0.52 to 1.01 m ahead of `base_footprint`. It was checked
on a synthetic image only; no live result is recorded yet.

**Files:** a reboot wiped the scratch folder named throughout this file,
with every frame and picture. The scripts were rebuilt from the session
transcript in `/home/pitosalas/tf54_recovered/`. **The frames are gone, so
the tests in TF54.3 need a new set**, saved outside `/tmp`.

**WiFi:** the first live drive ended in a network stall that froze several
nodes. The cause is not settled; the image streams to RViz are one suspect.

## TF54.2 — Decisions (approved by the user, 2026-12-11)

1. **Where it runs:** a node in dome_nav, beside `depth_cloud`. The feature
   stays in one repo and reuses F37's path into the costmap. The spec's line
   that dome_nav runs no detector needs an exception: this names no objects.
2. **Message:** `PointCloud2`, as F37 uses, for use on the robot only.
3. **Far limit:** a parameter, default 0.7 m.
4. **At a hazard:** steer around it, through the costmap only. No separate
   stop.
5. **Costmap:** a layer of its own in the local costmap, since the lidar and
   the depth camera would clear the marks in a shared one.

**Known cost:** a patterned rug is mostly marked (55 to 71 percent of the
zone in the two captured scenes), so Nav2 may refuse to cross one.

## TF54.3 and TF54.4 — Built, and checked with made-up images

`dome_nav/floor_clutter.py` (the rule), `floor_clutter_node.py`, the
`floor_clutter` unit, and `clutter_layer` in `nav2_params_explore_real.yaml`.
**Nothing here has run on the real camera or with the robot moving.**

**Same rule as the trial:** 0 of 130,560 blocks differed from `region_v5.py`
over 120 random images, at 12 ms a frame against 55. That was before the two
changes below.

**Two changes from what the user saw live:**

- **Groups under 5 touching blocks are dropped.** On clean carpet such groups
  were nearly all noise, and in a costmap each would be an obstacle with
  0.5 m of inflation.
- **A clean region must reach a side of the picture.** The nearest floor in
  view is only 25 cm wide, so a 12 cm sock filled more than 40 percent of it
  and passed as a floor of its own; its marks vanished at 0.46 m.

**With Nav2's own costmap node** (isolated ROS domain, a drawn 8 x 12 cm sock,
the robot stepped toward it 2 cm at a time):

| Case | Blocked cells |
|---|---|
| clean floor | 0 |
| sock 0.54 m ahead | 12, where the sock is |
| sock passing under the view, to 0.30 m ahead | 12 throughout |
| robot backed up, sock gone | 0 |

`raytrace_min_range` had to be 0.40. At 0.30 the sock's cells were cleared as
it left the view.

**Still open**

- The marks are lost if a Nav2 recovery clears the whole local costmap while
  the object is under the view (from general knowledge, not tested).
- Nothing starts the `floor_clutter` unit in dome2's `explore.launch.py`.
- Only the explore config has the layer.

## First session on the real camera (2026-12-12)

The user drove; dome_vision, `slam`, `nav2` and `floor_clutter` ran on the
robot. Images came at 10 Hz and were judged at about 3.2 Hz.

| Scene (grey carpet) | Result |
|---|---|
| Bare carpet | no marks |
| Black box, its lower edge in view | edge marked |
| Cable | marked; the cut-off carpet on its near side too |
| Paper scrap | marked |
| Black shoe filling the view | **shoe taken for floor, carpet beside it marked** |
| White tape right across | **marked, with the carpet beyond it; Nav2 stuck** |
| Rug | **blocks the robot (user's report; no frame saved)** |

No flat sock and no hardwood was seen.

**Why the shoe fails:** it is large, even, over 40 percent of the width and
runs out of the picture at a side, which is the rule for open floor.

**Why tape is marked:** a thin line with the same floor on both sides is a
hazard in F54's scope. Colour alone cannot tell it from a cable.

### Cable drive, by pad

Bag: `~/tf54_frames/drive1_cable_2026-12-12` (153 s, 98 MB).

| Moment | Travel | Marks sent | Blocked cells in the path |
|---|---|---|---|
| cable in view | 0.46 m | about 62 | 22 |
| cable out of view, about 6 s | 0.51 to 0.60 m | 0 | 19, then 16 |
| backing up | 0.39 to 0.19 m | 41 to 108 | 16 to 17 |

The lost cells were mostly on the near edge; Nav2 clearing under the robot is
the likely cause, not confirmed. The distance at which the cable is first seen
was not measured: it was already in the costmap at the start.

### Depth marks (F37, TF37.2), same session

- **Office chair 0.7 to 1.1 m ahead:** of 132 blocked cells, 85 were seen by
  depth only, 20 by lidar and depth, 6 by lidar only, 21 by neither. Most
  depth marks were 0.04 to 0.13 m high; the lidar is at 0.17 m.
- **Strays:** elsewhere, 1 to 7 points a frame still passed the filter. Of 9
  blocked cells ahead, 6 were seen by no sensor at that moment.

### Nav2 started alone (I31)

The `nav2` unit left an empty container on one of two starts. With it still
running, this loaded the servers from a second terminal:

```bash
ros2 launch nav2_bringup navigation_launch.py use_composition:=True container_name:=nav2_container use_sim_time:=false log_level:=warn params_file:=$HOME/ros2_ws/install/dome_nav/share/dome_nav/config/nav2_params_explore_real.yaml
```

Run it only when `ros2 component list` shows `/nav2_container` with nothing
under it. That container died between 09:40 and 09:42, cause unknown.

### RViz

- A cloud "blinks" with a transform error because it arrives 8 to 45 ms before
  the odometry transform for its time. The costmap is not affected.
- Loading the Nav2 panel crashed RViz on the user's machine; cause unknown.
