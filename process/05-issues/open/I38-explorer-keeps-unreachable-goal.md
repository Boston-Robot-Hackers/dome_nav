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

## Proposed fix (built 2026-12-15, see below)

1. **Recheck the current goal when the map updates.** If the explorer's own route
   check finds no way there, drop the goal and choose again.
2. **Accept a spot near a frontier** when the frontier itself cannot be reached
   but can be seen from there.
3. **Say what was left** when a run ends, for example "done, 6 frontiers not
   reachable".

Related: F50 (a run should not end on a stale map) changes the same ending rule.

## Built 2026-12-15, not yet run on the robot

1. **The route is rechecked on each new map.** With no path to within 0.3 m of the
   goal, it ends as `unreachable` and is not blacklisted. The 0.3 m matters: in
   `low5`, one map put goal 12 5 cm off the drivable floor, and the robot still
   reached it. Goal 16 was 50 cm off.
2. **A stop near each usable frontier no goal reaches**, before the run ends:
   F47's look code, limited by `near_frontier_m` (0.5 m, on for the robot, off in
   the sim). `near_frontier_m: 0` turns it off.
3. **The ending says how many frontiers were left**, in the log, in
   `session_end`'s `frontiers_left`, and aloud.

**Replayed on `low5`, `low6` and `low7`** (64 map checks): only goal 16 is dropped,
at 63 s instead of 108 s. The extra stops are 1, 3 and 2; frontiers left are 6, 11
and 8.

**Left:** one explore run on the robot. Shut a door while the robot drives to a goal
behind it. Expect `unreachable` within about 10 s of the map showing the door, and
the count at the end. Note whether the extra stops are worth their time; F47's
wider looks were not (300 s for about 2 m²).

## Run `i38`, 2026-12-15: the route check was not exercised

- **No door was shut on a goal**, and the map never lost the route to one. Nothing was
  dropped. Goal 2 was 5 cm off the drivable floor on one map and was rightly kept.
- **Nav2 shut down mid-run (I42)**, so the "done, 7 frontiers left" was not a real end.
- **Both extra stops were chosen while Nav2 was gone and were lost:** `look_pass` marks
  a look as taken before the node has sent it. Both were at places the robot had
  already been sent to, so their worth is doubtful.
