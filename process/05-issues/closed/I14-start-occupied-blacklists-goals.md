# I14 Explorer blacklists goals when the robot's start cell is occupied

**Status: fixed 2026-11-23** (unit-tested; not yet re-run on the robot).

## Symptom

Live run 2026-11-23 (map `n2301`, explorer on the VM, Nav2 on the robot).
After one move the robot sat at `(0.32, -0.53)`. Every following goal failed
within a tick with `GridBasedplugin failed to plan ... "Start occupied"`
(Nav2 error 205, `ComputePathToPose.Result.START_OCCUPIED`). The explorer
blacklisted each goal and picked another: 25 good frontiers blacklisted in
25 s, `reached: 0`.

## What was checked

- **The failure is about the start, not the goals.** Every planner error had
  the same start pose and a different goal.
- **The start cell really is lethal in the global costmap** (value 99), from
  a single `/map` cell at 100, 7 cm from the robot centre. `/scan` had no
  return closer than 0.625 m, so it is a phantom, not a real obstacle. Why it
  never clears is I17.
- **A second bug in the same path:** the existing wedge detector
  (`note_stuck`) stopped the session without setting `session_outcome`, so a
  wedged robot reported the default `EXPLORED_DONE` — "done" for a robot
  that couldn't move.

## Fix

- `on_goal_result` no longer blacklists a goal that failed with
  `START_OCCUPIED`; it counts toward the wedge detector instead. After
  `WEDGED_STUCK_LIMIT` (3) such failures from the same pose the session
  stops. Other planner failures still blacklist.
- A wedge stop now reports `NO_TARGETS_BLOCKED`.
- Failure logging moved into `report_goal_failure`.

## Tests

`test_start_occupied_does_not_blacklist_the_goal`,
`test_repeated_start_occupied_stops_as_blocked`,
`test_other_planner_failures_still_blacklist`, and an added assertion in
`test_wedge_same_pose_stucks_stop_session`. The first two and the wedge
assertion fail on the old code.

## Still open

- Live confirmation on the robot.
- `ExploreArea` has no `WEDGED` outcome; `NO_TARGETS_BLOCKED` is the closest
  truthful value. Adding one would change the `dome_nav_msgs` interface that
  dome_mission consumes.
