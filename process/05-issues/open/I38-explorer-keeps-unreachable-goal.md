# I38 The explorer keeps a goal it can no longer reach, then says only "done"

**Priority**: High (user, 2026-12-13)

**Date Created:** 2026-12-13

## Symptom

Run `low5` (bag `~/.dome/bags/low5`, 2026-12-13), goal 16 at map (8.82, 2.50).
The goal was beyond a door that the user shut during the run.

- By 18:39:05 the planned route left the room and ran through unmapped space.
- The explorer kept the goal until 18:39:49, when its 20 s no-progress limit ended it.
- It found no other goal and ended `EXPLORED_DONE` at 18:40:03, with six frontiers
  of useful size left and nothing said about them.

## What was checked

- **The explorer checks for a route only when it picks a goal.** After that,
  `check_stuck` watches for progress and nothing else.
- **Its own route check would not have gone outside.** `path_distance.py` uses
  known free floor only. Nav2's planner has `allow_unknown: true`.
- **All 133 cells of the six frontiers were rejected** at 18:39:50: 128 `no_path`,
  5 `keep_clearance_floor`, none by the blacklist.
- **Two of the six look approachable** (numbers 3 and 6 in the picture): floor
  within about 20 cm of them joins the robot's, wide enough for it. This is from
  the map at 18:39:44, not from a drive.

Picture: `scratchpad/tf37/patch_filter/low5/left.png`. Script: `left.py` beside it.

## Proposed fix, not yet planned

1. **Recheck the current goal when the map updates.** If the explorer's own route
   check finds no way there, drop the goal and choose again.
2. **Accept a spot near a frontier** when the frontier itself cannot be reached
   but can be seen from there.
3. **Say what was left** when a run ends, for example "done, 6 frontiers not
   reachable".

Related: F50 (a run should not end on a stale map) changes the same ending rule.
