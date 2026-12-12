# I17 A phantom obstacle under a stopped robot never clears

## Symptom

Live run 2026-11-23 (map `n2301`). After one move the robot stopped at
`(0.32, -0.53)`. `/map` held a single occupied cell (100) at `(0.29, -0.57)`,
7 cm from the robot centre, inside its 0.17 m footprint. The global costmap
inflated it, the start cell became lethal (99), and every plan failed with
`START_OCCUPIED` (I14).

## What was checked

- **No real obstacle:** `/scan` had no return closer than 0.625 m. The scan
  filters (`laser_filter.yaml`, `box_laser_filter.yaml`) don't cut by range,
  so that minimum is real.
- **Not a resumed map:** `n2301.posegraph` was first written 15 s after
  launch.
- **Why it persists:** slam_toolbox only adds a scan after the robot moves
  0.5 m (`minimum_travel_distance`; turning does not count, see I33), so a stopped robot never
  updates `/map`. The global costmap in `nav2_params_explore_real.yaml` is
  `static_layer` + `inflation_layer` only — its `obstacle_layer` was dropped
  (Pi CPU), so nothing raytraces the cell clear from live scans.

## Theory and options

Where the phantom came from is unknown: a stray return, a foot near the
robot as it started, or scan-matching drift during its first move.

Options, a decision for the user:

1. **Put an obstacle layer (with clearing) back into the global costmap.**
   Live scans would clear phantoms. Costs CPU on the robot, where Nav2 runs
   while it includes the safety stop (F36).
2. **Operator workaround** (current): teleop the robot ~0.5 m or turn it
   > 30° so slam_toolbox adds a scan, then resend the goal.
3. **An escape recovery** that backs out of an occupied start — F29,
   deferred.

Related: I13 (Kilted params rework) touches the same configs.

## Seen again: `f41demo3` (2026-11-30)

The run ended in a *"Start occupied"* wedge (planner error 205) at robot pose
(-3.31, 1.54). Detail: `process/04-tasks/results/TF41-results.md`, *Second partial
result*.

## Related evidence 2026-12-02 (run `f45run1`)

The run ended *"Start occupied"* with the robot's own cell at cost 99 in the
global costmap, 0.10 m from a small obstacle that **is** in the SLAM map.
The local costmap showed the robot's cell free. This is the wedge without a
phantom: a real mapped object. Detail:
`process/04-tasks/results/TF45-results.md`, TF45.8.

## Closed (2026-12-12): fixed by F46

- **The fix, since 2026-12-02:** the global costmap treats the cells under the
  robot as free (`footprint_clearing_enabled`). Nav2 applies it when a new
  `/map` arrives, so the explorer waits for one after a *"Start occupied"*
  abort (TF46.1a).
- **It has worked:** `thu11` and `fri01` each got *"Start occupied"*,
  recovered and reached later goals.
- **The abort still happens:** 10 more in the robot's logs from 12-04 to
  12-09, none twice at the same pose. The two episodes looked into were
  things below the lidar (F37), not phantoms.
- **Options 1 and 2 are dropped:** no obstacle layer in the global costmap,
  no teleop nudge.

**Reopen if** a run gets *"Start occupied"* repeatedly from one spot with
nothing really there.
