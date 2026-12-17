# I43 The explorer says "done" when something is blocking its only way out

**Priority**: not set

**Date Created:** 2026-12-16

## Symptom

Run `firstfloor` (2026-12-16, bag `~/.dome/bags/upstairs`). A wooden stool stood in
front of the only doorway out of the room.

- **16:25:00 to 16:25:23:** the robot reached 4 of 4 goals, all in that room.
- **16:25:37:** the run ended `EXPLORED_DONE`, *"4 of 4 goals reached, 18 frontiers
  left"*. Nothing said that a doorway was blocked, or where.
- **Up to 16:28:52:** the user restarted exploring seven times. No goal was sent.
  Five runs ended `EXPLORED_DONE`, with 18 or 9 frontiers left; the user stopped two.

## What was checked

- **The refusals were right.** At 16:25:24, 449 of 460 frontier cells were `no_path`,
  6 `keep_goal_outside_tolerance` and 5 `keep_clearance_floor`. Nav2's planner also
  found no path through the doorway, to (-2.55, -1.01), at 16:27.
- **The stool is the cause.** The camera shows it. The lidar puts its near legs about
  26 cm apart; the robot needs 34 cm. With its marks erased from the last saved map, a
  2.6 m route opens into the corridor, and reachable frontier cells go from 3 to 72 of
  280.
- **Nav2 and SLAM kept running.** This is not I42.

## Cause

The code does what the spec says (*Ending*). `no_path` counts as a *settled* refusal, so
a run whose every frontier is settled ends `EXPLORED_DONE`. `NO_TARGETS_BLOCKED` is kept
for other refusals: blacklisted, refused by the costmap, or too far.

That treats a frontier behind a movable object like one behind a wall.

## Possible fix (not agreed; needs a spec change)

- **End with a different outcome** when usable frontiers are left and `no_path` is why:
  `NO_TARGETS_BLOCKED`, or a new one. dome_mission also reads the outcome, so check what
  it does with each.
- **Name the blocked opening:** the narrow place nearest the robot that would open the
  way to the most frontier, with its position and gap width.

**To decide:** many complete runs also end with unreachable frontiers (`low5` 6, `low6`
11, `low7` 8; I38). A plain "any `no_path` left" rule would call those blocked too. The
rule needs a measure of how much lies behind the opening.

Related: I38 (added the count of frontiers left), F47 (`unentered`: places seen but not
entered, with their gap width).
