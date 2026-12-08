# F50 — A run does not end "no goals left" on a stale map

**Priority**: Low

**Date Created:** 2026-12-08

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: An exploration run ends when no usable goal has been found
for 14 ticks. If slam added no scan since the robot last moved, the map the
explorer is looking at is from before the move, and "no goals left" says
nothing about the place the robot is now in. This feature makes the run do
something about that before it ends. It is item 3 of I33; items 1 and 2 (the
slam settings) are done and checked on the robot.

## What is known

- **The ending rule today** (`explorer_manager_node.py`,
  `handle_no_target`): `NO_TARGET_PATIENCE` is 14 ticks at 1 Hz, so 14 s
  without a goal ends the run, `EXPLORED_DONE` or `NO_TARGETS_BLOCKED`.
- **`/map` is published every 10 s** (`map_update_interval: 10.0` in
  `mapper_params_online_async.yaml`), so a `/map` message always arrives
  inside those 14 s. **A new `/map` message is not a new scan:** in I33's
  run the map did not change by one cell though it kept being published.
- **Since the slam change slam adds a scan about every 0.27 m of travel**
  (I33). A move shorter than that, or a turn on the spot, still adds none.
- **A goal can be that short.** The smallest goal distance is 0.6 m and
  Nav2's `xy_goal_tolerance` is 0.5 m, so a goal counts as reached after as
  little as 0.1 m.
- **It has not been seen since the slam change:** not in the five runs
  checked on 2026-12-07, nor in `base2`–`base4`. It is a gap, not a fault
  that is biting.

## The change

- **The node knows whether a scan was added since the robot last moved.**
  How is TF50.0's question.
- **When patience runs out on a stale map, the run does not end.** It makes
  the map fresh first and looks again; only a "no goals left" on a fresh map
  ends it.
- **The telemetry says which it was:** the `no_frontier` and `session_end`
  rows record whether the map was fresh.

## Open questions

- **How the node learns a scan was added.** Candidates: compare `/map`'s
  content before and after the move (cheap, but 10 s late and blind to a
  scan that changes no cell); a slam_toolbox topic or service that reports
  the pose graph (unverified which exist on Kilted); `slam_manager`, which
  already talks to slam_toolbox, publishing it.
- **How the map is made fresh.** A turn on the spot adds nothing (I33). A
  short straight move does, but needs free floor ahead; BackUp was F29's
  subject and is deferred. Or wait, if a scan is merely late.
- **How long to keep trying** before ending anyway, and with which outcome.
- **Does `min_goal_dist_m` up or `xy_goal_tolerance` down remove the case?**
  If every reached goal moves the robot 0.3 m or more, the map is fresh
  after every goal. That is tuning with its own costs (`current.md`,
  *Decisions pending*); TF50.0 says whether it is enough alone.

## TF50.0 findings (2026-12-08)

Details are in `process/04-tasks/results/TF50-results.md`.

- **Which slam_toolbox output marks an added scan: not settled.** The
  headers declare a `pose` publisher and a graph-marker publisher. When each
  one fires is in the `.cpp` source, which is not on the robot. The bags
  don't record either topic.
- **Diffing `/map` works but is late:** up to 10 s on the robot. It is
  blind to a scan that changes no cell.
- **Short moves are common.** 7 of 61 reached goals on five runs moved the
  robot under 0.3 m. One of them, `thu11` goal 14, ended the run, before
  the slam change. None did on `base2`–`base4`.
- **Tuning alone would close the gap if `min_goal_dist_m −
  xy_goal_tolerance ≥ 0.3`.** That rests on I33's figure of one scan per
  0.27 m, and on tuning costs not yet weighed.
- **Recommendation, provisional:** decide first whether the tuning route is
  acceptable (TF50.1). If it is, F50 may need no new code. If not, settle
  the `pose` question with a short live check before choosing a method.

## Out of scope

- slam_toolbox's settings (done under I33).
- Frontier cleanup (F49) and the scorer.
- A stale map *during* a run, between goals. Only the ending is covered.

## How to Demo

**Setup**: the sim stack with the explorer, or the robot.

**Steps**:
1. Start an exploration with the robot placed so its first goal is under
   0.3 m of travel away and the rest of the area is unmapped (I33's setup:
   just inside a doorway).
2. Watch the telemetry at the point where no goal is left.

**Expected output**: the run does not end 14 s after the short goal. The
telemetry shows the map was stale, the step taken to refresh it, and then
either new goals or an ending recorded as on a fresh map.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
