# I46 A Nav2 goal can outlive the stop that should cancel it

**Priority**: High

**Date Created:** 2026-12-17

## Symptom

Found by reading the code, then reproduced with fake action clients. No sign of it in
54 recorded sessions. Three cases:

- **Stop while a goal is being chosen.** The tick takes about 0.2 s to choose, then sends
  the goal without looking at `state` again. The session is over and the robot drives.
- **Stop before Nav2 accepts.** `stop_exploring` and `cancel_active_goal` cancel only when
  `goal_handle` is set. The acceptance arrives later and the goal runs on.
- **Same spot chosen twice.** Results are matched to goals by position. A cancelled goal's
  late result ends and blacklists the newer goal at the same spot.

## Theory

Goals need a number, not a position. dome_mission has the same fault with both its
actions, so the fix is one shared class, `dome_common.single_goal.SingleGoal`.

## Closed 2026-12-17

The explorer sends its goals through `SingleGoal`, and looks at `state` again, under
`session_lock`, before it sends. A regression test covers each case. Tested with fakes; not run on the robot.
