# I40 The robot stands still about 0.65 m from a goal beside the glass table

**Priority**: not set

**Date Created:** 2026-12-14

## Symptom

Twice in two runs the robot stood still until the explorer gave the goal up as
`stuck`. Both goals were under or beside the glass table.

| | `low6`, goal 4 | `low7`, goal 6 |
|---|---|---|
| Goal sent | 12:38:11 | 13:02:48 |
| Time lost | 20.9 s | 26.8 s |
| Robot (map) | (0.93, 4.55) | (-4.34, 4.69) |
| Goal (map) | (1.49, 4.90) | (-4.02, 5.24) |
| Distance left at the end | 0.66 m | 0.64 m |
| Forward speed sent | -0.01 to 0.01 m/s | -0.11 to 0.07 m/s, mean 0 |
| Global costmap cost at the goal | about 64 | 99 (too close to an obstacle to stand there) |

## What was checked

- **Nav2 had a path all the time,** 0.8 m and 1.0 m long. The cost along its first
  part is 0 in the global costmap, then rises towards the goal.
- **No warnings or errors** in `/rosout`, and no recovery behaviour ran.
- **The controller itself sends almost no speed** (`/cmd_vel_nav`). Nothing
  downstream holds the robot back.
- **In `low6` nothing was marked within 50 cm of the robot** in the local costmap
  (12:38:24). It is not the rug edge.
- The distance left is just over the 0.5 m that counts as reached.
- Other goals at a similar distance (`low6` goals 6, 7 and 9) were reached, but the
  robot was already moving in their direction.

## Theory, not tested

The controller's costs balance at a standstill: the pull to the goal is weak this
close, and the rising obstacle cost cancels it. `GoalCritic` and
`PathFollowCritic` change over at 0.5 m; a gap between the two made the robot
crawl before (`TF46-results.md`).

## How to reproduce

From the recordings. Prints the speeds sent, the plans and the cost along them:

```bash
cd ~/ros2_ws/src/dome_nav
source ~/ros2_ws/install/setup.bash
python3 scratchpad/stuck_i40/stuck.py ~/.dome/bags/low6/low6_0.mcap 12:38:12.5 12:38:32 1.487 4.899
python3 scratchpad/stuck_i40/stuck.py ~/.dome/bags/low7/low7_0.mcap 13:02:50 13:03:14.5 -4.02 5.24
```

On the robot: not yet tried. Place it at rest about 0.65 m from a goal between the
table's legs, and send that goal.

## Next step, not yet planned

Find which critic holds it still, by replaying the moment with critics switched off
one at a time. Separately, the explorer could avoid goals the global costmap says
the robot cannot stand on, as in `low7`.
