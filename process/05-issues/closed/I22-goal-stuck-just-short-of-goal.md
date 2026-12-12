# I22 A goal is declared stuck 0.06 m from its target

**Priority**: Low

**Date Created:** 2026-12-02

## Symptom

`f41demo1` (2026-11-30), goal 5: the result was `stuck` with the robot 0.06 m
from the goal. That is well inside `xy_goal_tolerance` (0.5 m), so the goal
should have counted as reached.

## What was checked

Only noted in passing (`process/04-tasks/results/TF41-results.md`, first
result). Not investigated; one occurrence.

## Latest theory

None. Candidates to check: Nav2 had not yet reported success when the
explorer's no-progress timer fired; or the yaw tolerance was not met.

## Findings 2026-12-08

Offline, from `~/.dome/telemetry/explore-2026-11-30-f41demo1.jsonl`. The run
has no snapshots file, because it predates F45.

**What the data shows**

- **Goal 5:** sent at 17:22:16 from (1.62, -4.64), 1.19 m away. Declared
  `stuck` at 17:22:51, after 34.8 s, with the robot at (1.193, -5.777),
  0.06 m from the goal.
- **The stuck detector fires after 20 s with no progress** (`STUCK_T_S`).
  So the robot got within 0.06 m in about 15 s, then Nav2 sent no result
  for 20 s.
- **The robot did not move again.** Goal 6 was sent 1 s later, 2.17 m away.
  It was declared `stuck` after 20.8 s with the robot at exactly the same
  (1.193, -5.777). The session was then stopped by hand (`STOPPED`, 3.7 s
  later).
- **So the fault is not just about goal 5's tolerance.** After arriving,
  the robot made no motion on two goals in a row. That fits Nav2 stalling
  (the controller, or a goal it could neither finish nor fail). It fits an
  unmet yaw tolerance on goal 5 less well, because that would not stop goal
  6 from moving.

**What the data does not show**

- **Nav2's own state:** no Nav2 log, status or error code is recorded for a
  `stuck` result (the node cancels the goal itself), and there is no bag of
  this run here.
- **Whether `cmd_vel` was published, or the yaw error at arrival.**
- **Why the same thing happened twice more.** Across all explore telemetry
  here, three `stuck` results sit inside the 0.5 m `xy_goal_tolerance`:
  `f41demo1` goal 5 (0.06 m), `diag6` goal 9 (0.19 m) and `thu10` goal 7
  (0.18 m). The two later ones were not looked into.

**Note:** if it recurs, the evidence needed is the Nav2 log, or a bag with
`/cmd_vel`, `/plan` and the action status, for the minute after the arrival.

## Closed (2026-12-12): very likely I21's collision monitor lock

- **Two of the three goals are explained in I21:** `diag6` goal 9 and `thu10`
  goal 7 were the collision monitor's lock at a wall. It zeroes every command
  once enough scan points are inside its circle.
- **`f41demo1` goal 5 fits, but is not proven:** the robot froze on arrival
  and did not move for the next goal either. No bag was recorded.
- **The cure has held:** the monitor's circle has been 0.14 m since
  2026-12-03 (TF46.16). `thu11`, `fri01`, `kitchen` and `base2`–`base4` sent
  73 goals and none ended stuck.
- **Not this pattern:** `f14` (2026-12-05) stalled on all three goals without
  leaving its start. Noted in F29.

**Reopen if** a goal stalls within 0.5 m of its target again; record a bag.
