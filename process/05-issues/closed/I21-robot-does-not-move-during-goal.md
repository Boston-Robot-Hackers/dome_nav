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

## Evidence 2026-12-02 (run `f45run1`, with the bag)

- **Goal 3 stalled for 22 s with `/cmd_vel` at zero** (12:36:40–12:37:02);
  odometry agrees. The controller asked for no motion; the motors are not
  at fault.
- The robot's own cell was free in the local and global costmaps; map
  clearance 0.26 m; inscribed cost two to three cells away.
- **So a stall is not always a start-occupied wedge.** Why the controller
  finds no acceptable move there is not established.
- Detail: `process/04-tasks/results/TF45-results.md`, TF45.8.

## Evidence 2026-12-02 (run `f46run1`): two different stalls

- **Collision monitor:** goals 4–6, 64 s. The controller asked for
  0.06–0.14 m/s; `/cmd_vel` carried nothing; state `FootprintApproach`,
  approach. The robot had touched a doorjamb and stood within about a
  centimetre of it. With scan points inside the footprint the monitor
  zeroes every command, so the robot cannot leave.
- **Controller:** goal 1, the controller's own output fell to
  0.01–0.02 m/s with the robot's cell at cost 78 in the local costmap.
- Detail: `process/04-tasks/results/TF46-results.md`, TF46.5.

## Evidence 2026-12-02 (run `diag2`, Nav2 at `info`, with the bag)

- **The controller is the source.** In two open-floor stalls (goal 3; goals
  6–8 plus the next session's goal 1, 90 s) `/cmd_vel_nav`,
  `/cmd_vel_smoothed` and `/cmd_vel` agree at about 0.01 m/s. The collision
  monitor took no action in the long one.
- **Nav2 logs nothing but replans** during the long stall: a new path each
  second, no warning or error.
- **Both stalls have the path inside the local inflation band**, with the
  robot's own cell free: cost 99 on the path in the first, 78 at its start
  and a 60° turn needed in the second.
- The same path from the same pose was driven 9 s into the following goal.
- **Theory:** the inflation band is too narrow to give a gradient (radius
  0.20 m global, 0.25 m local, robot 0.17 m). Plans run inside the local
  band, where cost is 78 or more, and MPPI prefers not to move. Not tested.
- **Proposed fix:** TF46.7, a wider inflation with a gradual fall-off.
- Detail: `process/04-tasks/results/TF46-results.md`, *Run `diag2`*.

## Evidence 2026-12-02 (run `diag4`, source reading, experiment `band1`)

- **The theory above is not supported.** Widening the inflation to 0.5 m
  (run `diag4`) left two open-floor controller stalls and a worse run.
- **A gap in the MPPI critic thresholds** was found in
  `nav2_params_explore_real.yaml`: `GoalCritic` 0.5, `PathFollowCritic`
  1.4, so no critic rewards progress 0.5–1.4 m from the goal. Five of
  seven stalls had the robot in that range.
- **Tested on open floor (`band1`):** at 1.4 the robot crawls in the band
  (return legs 0.01–0.04 m/s) but does not stand still; at 0.5 it is
  quicker. `PathFollowCritic` is now 0.5.
- **Still open:** what turns the crawl into a stall. Candidate: cost on
  the path ahead, which every stall had (71–99 in the local costmap) and
  the experiment did not. Next test: the same legs beside a wall.
- Detail: `process/04-tasks/results/TF46-results.md`.

## Evidence 2026-12-02 (experiment `band2`, beside a wall)

- **Reproduced.** With `PathFollowCritic` at 1.4 and the robot 0.38 m from
  a wall, 7 of 12 straight legs of 1.0–1.4 m timed out at 25 s, median
  speed 0.03 m/s. At 0.5: 2 of 12 not reached, neither a crawl.
- **Cause, as far as tested:** the critic threshold gap plus cost on the
  path. Fix in place: `PathFollowCritic.threshold_to_consider` 0.5.
- **To close:** an explore run with no open-floor controller stall.
- Not covered by this: the robot ending against a wall, and `diag2` goals
  7 and 8, which stalled about 2.5 m from the goal.

## Evidence 2026-12-02 to 12-04: four causes, each with a cure in

Written up for TF46.6. Detail for every line is in
`process/04-tasks/results/TF46-results.md`, under the run named.

| Cause | Seen in | Which stage sent zero | Cure, now in |
|---|---|---|---|
| **Critic threshold gap** plus cost on the path ahead | `diag2`, `diag4`, `band2` | the controller | `PathFollowCritic.threshold_to_consider` 0.5; six values back to upstream (TF46.8) |
| **Goal beside a wall** | `diag6` goals 7 and 9, `wed03` | the controller, then the monitor | clearance floor 0.37 m at the goal (TF46.9, 12, 17) |
| **Goal in an unknown cell behind a wall** | `thu08` goals 12 and 13 | the controller | path distance, on by default (TF46.15, TF30.11) |
| **The collision monitor's lock** at a wall | `f46run1` goals 4–6, `diag6` goal 9, `thu10` goals 7–9 | the collision monitor | monitor footprint a 0.14 m circle (TF46.16) |

**After the cures:**

- `band3` (wall legs, upstream values): 0 of 12 legs not reached.
- `thu11`: 14 goals, **none stuck**; the monitor never acted.
- `fri01` (path distance on): 13 goals, **none stuck**, none sent to an
  unknown cell.
- Wall test (2026-12-04): at 2 cm from a wall the monitor passed a
  hand-published command, nose-on and side-on.

**What still stops the robot, and is not this issue:**

- Things below the lidar (cables, a chair wheel, a leg): 3 aborts in
  `thu11`, 2 in `fri01`. F37.
- A plan squeezed past a gap when the goal lies beyond it: a preference
  in the planner, not a ban (TF46.11, TF46.18).

**Not explained:** `f41demo1` goal 6 and `f41full3-3` goal 4, from before
any bag was recorded. `diag2` goals 7 and 8 stalled about 2.5 m from the
goal, outside the critic gap; no later run repeated it.

## Resolution (closed 2026-12-04)

**Closed (owner).** Two runs in a row have no stuck goal, and each cause
found has a fix that has been run on the robot. Reopen if a goal ends
stuck with nothing in the way.
