# I49 A 7 cm object is knocked over though low-obstacle marking is on

**Priority**: not set

**Date Created:** 2026-12-29

## Symptom

Run `disc4` (2026-12-29, 13:39 to 13:51, `dm discover MAP=disc4`; no bag).
The user drove the robot with Nav2 goals among about 8 small things stood
on the floor. The robot knocked over a small figure about 7 cm high and
pushed it about 1.4 m, from map (1.16, 2.98) to about (1.96, 4.09).

- **Low-obstacle marking was on.** It is the default of `dm discover`
  (`LOW=0` turns it off): dome2's `explore.launch.py` starts the
  `depth_cloud` unit, and the local costmap's voxel layer marks from
  `/dome_nav/depth_marks` (`config/nav2_params_explore_real.yaml`,
  source `depth_mark`).
- **The figure is inside the marking band, barely.** The band is 0.04 to
  0.30 m high, out to 1.5 m. Label-free discovery measured the figure at
  0.066 to 0.078 m, so about 3 cm of it is above the band's floor.
- The positions and the height are from dome_semantic's record of the run,
  `~/.dome/discovery_runs/disc4/2026-12-29-133929/objects.json`
  (objects 7, 10 and 32).

## What was checked

Only the configuration, by reading it. Nothing was measured: the run has
no bag, so what the costmap held when the robot hit the figure is unknown.

## Theories, none tested

1. **The figure never became a mark.** `depth_cloud` keeps a reading only
   if it stayed within `steady_tolerance_m` (0.03) of one place for
   `frames_in_a_row` (5) frames and belongs to a patch of at least
   `min_patch_area_cm2` (10). A strip 3 cm high on a figure about 5 cm
   wide is about 15 cm2 seen square on, and less at an angle or when part
   of it reads below 4 cm.
2. **It was marked, and the plan went through it all the same.** The marks
   reach only the local costmap; the global costmap has no obstacle layer,
   so the path is planned through the figure and only the controller can
   leave it, once the mark exists within 1.5 m.
3. **It was outside the camera's view when hit.** The depth image is 70
   degrees wide and looks forward. A turn in place, or a pass close beside
   the figure, moves the robot's body through floor the camera is not
   looking at; and close in front the floor drops below the image.

## How to reproduce

Needs the robot, a saved map of the room, and rviz2 on the VM. Use an
object 6 to 8 cm high and about 5 cm wide.

1. Start navigation on the saved map and set the robot's pose in rviz2:

       dm nav2 MAP=<map>   # pi
       dm rviz   # vm

2. Record, so the result can be read afterwards:

       dm bag   # pi

3. **Test A, is it marked?** With the robot standing still, stand the
   object 1.0 m straight ahead. In rviz2 show the local costmap and the
   cloud `/dome_nav/depth_marks`. Wait 5 s.
   - No points on the object and no cell marked: theory 1. Repeat at
     0.5 m and 1.5 m, and with the object turned, to find where it fails.
   - Marked: go on to B.
4. **Test B, is it avoided?** Give a Nav2 goal 2 m straight ahead, the
   object on the line. Watch whether the robot goes round it.
   - It drives into a marked object: theory 2. Note from the bag the
     distance at which the mark appeared and what `/cmd_vel_nav` did.
5. **Test C, the side.** Stand the object 0.25 m to the robot's left, level
   with its centre, outside the camera's view, and give a goal that needs
   a left turn in place. Contact here is theory 3.

Each test takes about two minutes. Keep a hand on the stop.

## Next

Run A, B and C and record which theory holds; the fix depends on it
(a lower patch limit or band floor for 1, marks in the global costmap for
2, keeping marks while the object is out of view for 3).
