# I21 Robot does not move for a whole goal, with nothing in the way

**Priority**: Medium

**Date Created:** 2026-12-02

## Symptom

During an exploration goal the robot stays where it is until the explorer
abandons the goal as stuck (no progress for 20 s).

- **`f41demo1` (2026-11-30):** goal 6, no movement for 20.8 s.
- **`f41full3-3` (2026-12-02):** goal 4 moved 0.17 m in 27.8 s; goal 11
  moved 0.02 m in 20.8 s. The owner watched both and saw no obstacle.

## What was checked

- **Clearance from the recorded SLAM map** (`f41full3-3`): goal 11 started
  0.20 m from a mapped wall cell, against a 0.17 m `robot_radius`; goal 4
  started 0.50 m clear.
- **How goal 11's start came about:** goal 10 was counted as reached 0.24 m
  short of its target, inside `xy_goal_tolerance` (0.5 m).
- **Nav2 log (warn level):** nothing in either window except *"Failed to get
  result for follow_path in node halt"* as goal 4 was abandoned. No
  *"Start occupied"*.
- **Not recorded:** velocity commands and both costmaps.

Detail: `process/04-tasks/results/TF41-results.md`, *Fourth result*.

## Latest theory

- **Goal 11:** start-in-inflation (`notes.md`, *Bug 2*; F29 is the deferred
  cure). Not confirmed.
- **Goal 4 and `f41demo1` goal 6:** unexplained.
- **Next:** the diagnostic bag run in `current.md` records `/cmd_vel`,
  `/cmd_vel_smoothed` and the costmaps.
