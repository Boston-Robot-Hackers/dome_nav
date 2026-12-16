# I44 slam takes one room for another and folds the map

**Priority**: not set

**Date Created:** 2026-12-16

## Symptom

Run `firstfloor2` (2026-12-16, bag `~/.dome/bags/firstfloor2`). Walls are rough, two
neighbouring rooms lie on top of each other, and the run ended early.

- **17:01:51:** the robot's place on the map jumped 2.5 m in one step. Goal 11 was
  aborted in that second (*"Resulting plan has 0 poses in it"*).
- **17:02:25 and 17:02:39:** goals 13 and 14 were aborted, *"Start occupied"*.
- **17:02:59:** `EXPLORED_DONE`, 10 of 14 goals reached, 24 frontiers left, every one of
  their cells `no_path`.

## What was checked

- **Odometry did not jump.** Its largest step between messages is 2 cm and its longest
  gap 55 ms. Its turning agrees with scan-to-scan matching of the lidar to about 1.5 %,
  its forward travel to about 4 %.
- **The raw IMU and wheel data were not in the bag**, only the EKF's `/odom`.
- **The run was replayed through slam_toolbox** with this package's config, for the
  first 180 s of the bag, one replay each:

| Replay | Biggest jump | Total corrections |
|---|---|---|
| as recorded | 2.72 m | 12.9 m, 136 deg |
| scan stamps 0.1 s earlier | 2.70 m | 9.1 m, 80 deg |
| loop closing off | 0.33 m | 8.8 m, 115 deg |
| loop closing off, stamps 0.1 s earlier | 0.35 m | 5.2 m, 59 deg |

With loop closing off, both maps have clean walls and separate rooms. Pictures and
scripts: `scratchpad/i44/`.

## Cause

A false loop closure: slam matched the second room to the first, beside it. Which of the
`loop_*` settings let it through was not looked into.

## Fix (2026-12-16)

`do_loop_closing: false` in `config/mapper_params_online_async.yaml`, with a test in
`test_slam_params.py`. The sim's config is unchanged.

**The cost:** drift is no longer corrected when the robot comes back to a place after a
long loop. Ordinary scan matching still runs.

**It also reaches `dm nav2`:** `localize_params` copies this file, so finding the robot on a
saved map now runs without loop closing too. Not tried.

## Run on the robot: `firstfloor3` (2026-12-16, bag `firstfloor3-20261216-1729`)

The same floor on a new map. Rooms are separate and the loops meet; some walls are drawn
double (`scratchpad/i44/firstfloor3.png`). 19 of 28 goals reached; the user stopped it.
Slam made corrections of up to 3.5 m. They were needed: the wheels had spun (dome2/I04).

## Left

- **Do not resume `firstfloor2`:** it was saved folded.
- **Stricter loop matching**, so that loop closing can come back. Try it on this bag.
- **Late scan stamps, not fixed here.** `ldlidar_stl_ros2` stamps a scan when it is
  published, after the turn is over (`src/demo.cpp:234` and `:249`). Scans fit the
  odometry best when moved about 0.1 s earlier; at 1 rad/s that is about 6 degrees.

Related: I43 (the other early end that day; its cause was a blocked doorway), dome2/I01
(`map -> odom` drifting about 1 m: slam's corrections may be part of it, not checked).
