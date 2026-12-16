# I45 The collision monitor holds the robot still and nothing backs it out

**Priority**: not set

**Date Created:** 2026-12-16

## Symptom

Run `firstfloor3` (2026-12-16, bag `~/.dome/bags/firstfloor3-20261216-1729`). The robot
stood beside a sofa at map (11.59, 0.52) from 17:37:40 to 17:38:32, until the user gave it
a small nudge with the page's arrow. Then it drove on.

- **Goal 15** was aborted just before, *"Start occupied"*, at (11.52, 0.58).
- **Goals 16 and 17** ended `stuck` after 20.8 s each, and were blacklisted.

## What was checked

- **The collision monitor held it:** `/collision_monitor_state` shows action 3
  (`FootprintApproach`) for nearly all of that time.
- **Nav2 kept asking to move:** `/cmd_vel_nav` averaged 0.12 to 0.18 m/s forward, while
  nothing came out on `/cmd_vel_nav2` or `/cmd_vel`.
- **This is not I40.** There the controller itself sends almost no speed.

## Next

- **How close was the sofa really?** Compare the scan and the depth marks with the
  footprint at 17:37:40.
- **Decide how the robot gets out:** for example, the explorer sees that the monitor is
  holding it and backs up a little, and does not blacklist the goal.

Related: I40, I39.
