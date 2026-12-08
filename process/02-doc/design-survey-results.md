# Results for `design-survey.md`

**Version:** 1

**Last edited:** 2026-12-07

Moved here from `design-survey.md` section 6 on 2026-12-07, unchanged.
The design note keeps the conclusions; this file keeps the measurements.

## Probe result 2026-12-01: the place graph on saved maps

Source: `scratchpad/room_probe/`, picture `rooms_all.png`.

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
- **That test can now be run** (2026-12-07): `thu11` and `fri01` ended
  `EXPLORED_DONE`, and their last map snapshots were kept. The `f11`
  series has openings the robot did not enter, for the *not entered*
  door class.

## Recording result 2026-12-01: what the depth camera sees

Source: `~/bags/survey1`, `~/bags/survey2`; scripts and pictures in
`scratchpad/survey_probe/`. Both bags were deleted 2026-12-04, so the
figures below cannot be recomputed.

- **The floor is seen well:** a clean plane from 0.37 m to 1.5 m ahead,
  height noise 1–3 mm. Beyond 1.5 m the floor height drifts by 10–65 mm.
- **Nothing is measured closer than 0.36 m.**
- **How far a low object is seen depends on the object.** The first
  figures (single frames, whole-pixel disparity) were replaced by the F72
  measurement below; the old table is in git at `4f9f227`.
- **Cause of the coarse depth: whole-pixel disparity.** A depth frame
  holds 95 distinct values (34.2 m / 1…95). Steps are about 3 cm at 1 m
  and 12 cm at 2 m; the 0.36 m minimum is disparity 95. `dome_vision`
  sets neither subpixel nor extended disparity. Filed there as **F72**.
- **F72 measured 2026-12-01** (`~/bags/f72_appr_ext`, `f72_appr_ext2`;
  full table in `dome_vision` TF72.3). With extended disparity on:
  - **The near limit is fixed:** the box is a solid block from 2.0 m down
    to 0.15 m. Extended disparity is now the robot default.
  - **The patterned brick (78 mm) is poorly seen at every range,**
    2.0 m to 0.2 m: thin horizontal stripes covering 16–26% of its face,
    the rest no reading. This is the printed pattern, not range.
  - **Box (70 mm) and ukulele (90 mm) are seen from 2.0 m, the upright
    can from 1.4 m.**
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
