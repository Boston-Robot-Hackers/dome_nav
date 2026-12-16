# TF37 Low obstacles from OAK-D depth, for Feature F37

**Date Created:** 2026-11-23

Task file name must be `TFNN-<slug>.md` where `NN` matches the feature number.

Each step is numbered `TFNN.N`, matching this file's own `TFNN` (e.g. `TF03.0`,
`TF03.1`, ...), starting at `.0`.

For each task step, add a test when feasible. If not feasible, note why.

**Deferred 2026-11-23** by the user; moved back to `notdone/` 2026-12-08. Approved to start 2026-12-10 (all steps).

## Status

| Step | Title | Status |
|---|---|---|
| TF37.0 | Survey the depth stream on the robot | done 2026-12-10 |
| TF37.1 | Depth → point cloud | done 2026-12-10 (tests in TF37.4's pass already written) |
| TF37.2 | Cloud as a local-costmap observation source | marks and clears live (2026-12-10); stray-mark filter built (2026-12-11); patch-size rule (10 cm²), higher clearing limit (2.0 m) and motion-following steadiness rule built (2026-12-13); run `low7` (2026-12-14) marked a can and a 6 cm block and went round both; a can on its side marks in replay and tests, never run on the robot (closed without it, user, 2026-12-15). The rug edge moved to F54 (user, 2026-12-14); F54 deferred 2026-12-15, so it is a known limitation in F37 |
| TF37.3 | `collision_monitor` source | moved to F56 (user, 2026-12-14) |
| TF37.4 | Test-writing pass | done 2026-12-14 |
| TF37.5 | Verify on the robot | dropped (user, 2026-12-15): `low7` showed the demo; load is in the results |
| TF37.6 | Options on `dm explore` | done 2026-12-13 (in dome2); `LOW=1` run on the robot; on by default 2026-12-15 (`LOW=0` turns it off) |

## TF37.0 — Survey the depth stream on the robot

**Description**: With `--options "d vi"` running, record:

- `/oak/depth` rate, encoding and resolution; whether depth is aligned to RGB.
- Which `CameraInfo` matches the depth image (`/oak/camera_info` or another).
- The depth image's `frame_id` and its TF to `base_link`.
- Pi CPU with vision alone, as the baseline.

Record findings in `process/02-doc/notes.md`.

**Test**: manual — needs the robot and the OAK-D.

## TF37.1 — Depth → point cloud

**Description**: A new launch unit, `depth_cloud` (robot only), starts
`depth_image_proc`'s `point_cloud_xyz_node` (outside package) on
dome_vision's `/oak/depth_small` and publishes `/dome_nav/depth_points`.
The source topics come from **dome_vision/F73** (decided 2026-12-10, after
TF37.0 found `/oak/camera_info` does not match `/oak/depth` and the full
frame is too heavy to move). The cloud is 320x180, so no further
downsampling is planned.

**Test**: a launch-unit test with the fake `BetterLaunch` (as
`test_launch_units.py`): the unit starts the converter with the expected
remaps. Manual: `ros2 topic hz` on the cloud.

## TF37.2 — Cloud as a local-costmap observation source

**Description**: Add the cloud to the local costmap's `voxel_layer`
`observation_sources` in `nav2_params_explore_real.yaml` (nav mode will use
the same file, F36 TF36.3), marking and clearing, with
`min_obstacle_height` set above the floor.

**Added 2026-12-11, the stray-mark filter.** Depth noise marks cells on an
empty floor. dome_nav's `depth_cloud_node` replaces `point_cloud_xyz_node`
and publishes two clouds:

- `/dome_nav/depth_points`, every reading, for the clearing source.
- `/dome_nav/depth_marks`, only readings inside the marking band in the same
  pixel for 3 frames in a row, for the marking source.

**Added 2026-12-13, the patch-size rule.** Steady readings mark only if they
form a patch showing at least 10 cm² of surface (`min_patch_area_cm2`). 25 cm²
dropped a can while the robot turned. `depth_clear` takes readings up to 2.0 m
high, so that marks 20 to 30 cm up clear.

**Changed 2026-12-13, the steadiness rule follows the robot.** The same-pixel
rule never marked a can on its side that the turning robot passed (`low5`). Now a
reading marks if each of the previous 4 frames had a reading within 3 cm of the
same place in `odom` (`frames_in_a_row` 5, `steady_tolerance_m`). The node holds
the newest image until the robot's pose at its time has arrived.

Still to check on the robot: marks drop on an empty floor in the costmap,
and a can marked while the robot is still stays marked through a turn.

**Test**: manual — a low obstacle is marked and clears when removed. For the
filter (written in TF37.4): a place seen in 5 frames marks and one seen in 4
does not; a frame without it breaks the run; a place 2 cm off counts as the same
and one 4 cm off does not; an object keeps its marks while the camera turns; an
image whose pose never arrives marks nothing; a patch under the
area limit is dropped and one over it kept, at two distances; heights follow
from the camera pose; the costmap's marking source reads the filtered cloud.

## TF37.3 — `collision_monitor` source

**Moved to F56** (user, 2026-12-14): a feature of its own, low priority. F37 closes
without it. The number stays so that later steps keep theirs.

## TF37.4 — Test-writing pass

**Description**: Make sure the launch-unit changes are covered and the suite
passes with `python3 -m pytest test/`.

**Test**: the suite itself.

**Written 2026-12-14:** `test_depth_filter.py` (the rules one by one) and
`test_depth_cloud_node.py` (the node on made-up floors: a can upright and on its
side, an empty floor, things too low or too small, a turning robot, images whose
pose is late). `depth_scene.py` draws the depth images; they carry no noise, so
they say nothing about false marks. Checked by breaking a copy of the code in 15
ways: each one fails a test.

## TF37.5 — Verify on the robot

**Description**: Run the F37 demo: a low obstacle in the path, the robot
plans around it. Record CPU before and after.

**Test**: manual only — launching moves the robot.

**Dropped (user, 2026-12-15).** Run `low7` (2026-12-14) showed the demo: it
marked a can and a 6 cm block and went round both. The load is already in
`results/TF37-results.md`: `depth_cloud` 10–14% of one core, `dome_vision`
23%, robot still and right after the `low3` run with `LOW=1`.

## TF37.6 — Options on `dm explore`

**Description**: `dm explore MAP=x LOW=1` also starts the camera and the
`depth_cloud` unit. **On by default since 2026-12-15** (user);
`LOW=0` turns it off. (`CLUTTER=1`, for F54's
`floor_clutter`, stays but is not part of F37: F54 was deferred 2026-12-15.) `LOW` becomes the default once the stray marks are settled
(TF37.2). The code is in dome2: `explore.launch.py` and the `Makefile`.

**Test**: dome2's `test_activity_launch.py` (what is included for each option)
and `test_makefile_forwarding.py` (what `dm` passes on).
