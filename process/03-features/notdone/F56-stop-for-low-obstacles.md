# F56 — Stop for low obstacles the costmap missed

**Priority**: Low

**Date Created:** 2026-12-14

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: The depth camera's marks also feed `collision_monitor`, so the robot
slows and stops for a low thing it did not steer round. Today that monitor uses the
lidar only, which sees nothing below about 17 cm.

Split from F37 (its step TF37.3) by the user, 2026-12-14, as low priority. F37 steers
round low things and was seen to work in run `low7`. This is the second line of
defence. **Not approved to start.**

## What was measured (replay of `low6` and `low7`)

Figures in `process/04-tasks/results/TF37-results.md`, *Stopper replay*.

- **The live marks alone would almost never act:** 1 camera frame in two runs. The
  nearest mark is 0.30 m ahead of the robot's centre; closer things are out of view.
- **With a 3 s memory of marks** it acts on the `low6` post, about 1.5 s before the
  closest moment. It also slows the robot once for nothing (`low6`, 12:37:39, a place
  the robot then drove over).
- **A source that goes quiet stops the robot** (Nav2 `kilted` source). So the source
  must be off when `depth_cloud` is not running.

## Risks

- **A false mark that is never seen again** holds the robot until it turns or backs
  away. The explorer gives the goal up after 20 s without progress.
- **If the camera stops,** the robot stops within `source_timeout` (1 s) and stays
  stopped. Safe, but it looks like a fault: the only sign is a Nav2 warning.
- **No recording has a low object in the robot's way** that the costmap missed. Only
  the manual test shows the stopper working.

## How to Demo

**Setup**: robot on an open floor, master stop in hand, Nav2 running with `LOW=1`. The
low marks are taken out of the local costmap for the test, so only the stopper can act.

**Steps**:
1. Put a can in the robot's way and send it to a goal beyond the can.
2. Take the can away and send the same goal.
3. Start again with `LOW=0` and send the same goal.

**Expected output**: it stops before touching the can; with the can gone it drives
through without slowing; with `LOW=0` it drives normally.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
