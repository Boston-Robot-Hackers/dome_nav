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
| TF37.2 | Cloud as a local-costmap observation source | marks and clears live (2026-12-10); stray-mark filter built and running (2026-12-11), not yet checked in the costmap |
| TF37.3 | `collision_monitor` source (no longer optional, user 2026-12-13) | not done |
| TF37.4 | Test-writing pass | not done |
| TF37.5 | Verify on the robot | not done |
| TF37.6 | Options on `dm explore` | done 2026-12-13 (in dome2); `LOW=1` run on the robot, `CLUTTER=1` not yet |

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

Still to check on the robot: marks drop on an empty floor in the costmap,
and a can marked while the robot is still stays marked through a turn.

**Test**: manual — a low obstacle is marked and clears when removed. For the
filter (written in TF37.4): a pixel in the band for 3 frames marks and one
for 2 does not; a reading outside the band breaks the run; heights follow
from the camera pose; the costmap's marking source reads the filtered cloud.

## TF37.3 — `collision_monitor` source

**Description**: The cloud also feeds `collision_monitor` (decided by the user,
2026-12-13). Add it as a `pointcloud` source with matching height limits.

**Test**: manual — the robot slows/stops before a low obstacle.

## TF37.4 — Test-writing pass

**Description**: Make sure the launch-unit changes are covered and the suite
passes with `python3 -m pytest test/`.

**Test**: the suite itself.

## TF37.5 — Verify on the robot

**Description**: Run the F37 demo: a low obstacle in the path, the robot
plans around it. Record CPU before and after.

**Test**: manual only — launching moves the robot.

## TF37.6 — Options on `dm explore`

**Description**: `dm explore MAP=x LOW=1` also starts the camera and the
`depth_cloud` unit, `CLUTTER=1` the camera and `floor_clutter` (F54). Both are
off by default. `LOW` becomes the default once the stray marks are settled
(TF37.2). The code is in dome2: `explore.launch.py` and the `Makefile`.

**Test**: dome2's `test_activity_launch.py` (what is included for each option)
and `test_makefile_forwarding.py` (what `dm` passes on).
