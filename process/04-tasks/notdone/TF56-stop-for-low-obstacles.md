# TF56 Stop for low obstacles the costmap missed, for Feature F56

**Date Created:** 2026-12-14

Proposed, not approved. Moved from TF37.3.

## Status

| Step | Title | Status |
|---|---|---|
| TF56.0 | Memory of near marks in `depth_cloud_node` | not done |
| TF56.1 | A stop zone for low things | not done |
| TF56.2 | On only with `LOW=1` | not done |
| TF56.3 | Replay on recorded runs | not done |
| TF56.4 | Test-writing pass | not done |
| TF56.5 | Verify on the robot | not done |

## TF56.0 — Memory of near marks in `depth_cloud_node`

**Description**: A third topic, `/dome_nav/depth_near`: marks within 0.6 m of the
robot, kept in the `odom` frame as it moves.

- Dropped when the camera sees that place again with nothing there, or when it is more
  than 0.6 m away. Not dropped by time alone: a robot waiting in front of a thing must
  not forget it.
- Marks inside the robot's own circle (0.16 m) are left out, or one false mark under
  the robot would hold it for good.
- Published for every image, empty or not: Nav2 stops the robot when a source is quiet.

**Test**: a mark out of view is kept; one seen empty, too far or under the robot is not.

## TF56.1 — A stop zone for low things

**Description**: `LowApproach` in `collision_monitor`: action `approach`, circle of
0.17 m, `time_before_collision` 1.0 s, 6 points, source `depth_near` only. It slows the
robot in the direction it is going; backing off or turning away stays possible.
`FootprintApproach` stays as it is, limited to `scan`.

**Test**: each zone names only its own source.

## TF56.2 — On only with `LOW=1`

**Description**: The source and zone are `enabled: false` in
`nav2_params_explore_real.yaml`. `start_nav2` turns them on through `write_config`
when `low_obstacles` is set; dome2's `explore.launch.py` passes it. Two repos change.

**Test**: both are on in the written config with the option, and off without it.

## TF56.3 — Replay on recorded runs

**Description**: Run the new node code on `low6` and `low7` before it goes on the robot.
Pass: it acts at the post in `low6`, and at most one false slow-down in the two runs.
Starting point: `scratchpad/tf37/stopper/stopsim.py`.

**Test**: none; it is a measurement.

## TF56.4 — Test-writing pass

**Description**: Write the tests named in the steps above.

**Test**: `python3 -m pytest test/`.

## TF56.5 — Verify on the robot

**Description**: Run F56's demo.

**Test**: manual only, master stop in hand.
