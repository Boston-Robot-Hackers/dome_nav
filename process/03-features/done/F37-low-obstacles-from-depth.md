<style>
p { margin-bottom: 1.2em; }
</style>

# My doc
...

# Feature description for feature F37

Feature file name must be `FNN-<slug>.md` where `NN` matches the feature number.

# F37 — Low obstacles from OAK-D depth

**Priority**: Medium

**Date Created:** 2026-11-23

**Done:** yes (2026-12-15)

**Tasks File Created:** yes

**Tests Written:** yes (TF37.4, 2026-12-14)

**Test Passing:** yes (TF37.4, 2026-12-14)

**Description**: The 2D lidar sees one horizontal slice, at its mounting
height (~0.105 m on dome2). Anything lower is invisible to slam_toolbox and
to both costmaps: the planner treats it as free floor, sends the robot into
it, and the robot wedges.

This happened live on 2026-11-23 (map `n2302`, TF36.5): the robot chased
frontiers near `(-6.5, 5.6)`, ran into an obstacle below the lidar's view,
and ended wedged at `(-5.6, 3.7)`. The explorer's wedge stop (I14) ended the
session correctly as `NO_TARGETS_BLOCKED`, but nothing could see the
obstacle coming.

This feature adds the OAK-D's depth as a **second obstacle source** for Nav2,
so low obstacles get marked (and cleared) in the local costmap.

### Approach

- **Source:** `/oak/depth_small` and its own camera info, from
  **dome_vision/F73** (decided 2026-12-10). The full `/oak/depth` is 4.1 MB a
  message and has no matching camera info (TF37.0).
- **Conversion:** depth image + camera info → `PointCloud2`, in dome_nav's
  own `depth_cloud_node` (2026-12-11; it was `depth_image_proc`'s
  `point_cloud_xyz`). It publishes two clouds: every reading, for clearing,
  and the readings steady in the marking band for 3 frames, for marking.
- **Costmap:** add the cloud as a second `observation_source` on the local
  costmap's `voxel_layer`, marking and clearing, with a floor cut-off
  (`min_obstacle_height`) so the tilted camera doesn't mark the floor.
- **Safety:** the same cloud as a `collision_monitor` source moved to F56 (2026-12-14).
- **Placement:** robot only (Nav2 is robot-only while it includes the safety
  stop; spec → *Node placement*). Likely a new unit, or part of `nav2`.

### Constraints

- **Optional at runtime.** Nav2 must still run without dome_vision; the depth
  source is a soft topic dependency, not a package dependency.
- **Pi CPU.** Conversion and voxel marking at ~10 Hz add to Nav2 + vision on
  the robot. Downsample the cloud (voxel grid, or a near-floor height band).
- **Forward only.** The camera covers what's ahead; backing up and turning
  stay blind below the lidar plane.

### Hit again, 2026-12-13 (run `six1`)

While exploring, the robot hit the wheel of a chair's pedestal, about 4 to 5
inches (10 to 13 cm) tall by the user's estimate: below the lidar plane, at
about 17.5 cm. Neither the camera nor the `depth_cloud` unit was running;
`dm explore` starts neither. `collision_monitor` was running, on the lidar only.

**Agreed (user, 2026-12-13):** the emergency stopper must see low things too.
**Changed (user, 2026-12-14):** that is F56, a feature of its own with low priority;
F37 closes without it. Still to settle: whether `dm explore` starts the camera and
`depth_cloud` by itself.

### Known limitation: a rug's edge (user, 2026-12-15)

The depth marks still mark a rug's edge (the `low5` replay). It tops out near
5 cm, like a can on its side, so no height limit separates the two. It was
handed to F54 on 2026-12-14; F54 was deferred on 2026-12-15 without solving
it. F37 closes with it unsolved.

### Open questions (settle in TF37.0)

- Does `/oak/camera_info` describe the depth stream, or only RGB? Is depth
  aligned to RGB?
- The depth camera's TF frame and its extrinsics in the URDF (z 0.075, 5°
  down per the 2026-11-12 URDF chore) — accurate enough for floor
  filtering?
- Achievable rate and CPU cost on the Pi 5.

## How to Demo

**Setup**: robot in a space with a low obstacle (below ~0.1 m, e.g. a book
or a low step) in the robot's path. dome_vision running with depth.

**Steps**:
1. Robot: `bl dome2 robot.launch.py --options "d vi sl n" --map_name f37demo`
   (plus whatever unit or option F37 adds for the depth source).
2. Show the local costmap in RViz/Foxglove: the low obstacle is marked.
3. Send a `NavigateToPose` goal behind the obstacle.

**Expected output**: the robot plans around the low obstacle instead of
driving into it; with the obstacle removed, the cells clear.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
