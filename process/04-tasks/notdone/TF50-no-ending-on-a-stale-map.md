# TF50 — A run does not end "no goals left" on a stale map (F50)

**Date Created:** 2026-12-08

Feature: `process/03-features/notdone/F50-no-ending-on-a-stale-map.md`.

## Status

| Step | Title | Status |
|---|---|---|
| TF50.0 | Find how the node can learn a scan was added | partly done (2026-12-08); slam_toolbox `.cpp` not on the machine |
| TF50.1 | Settle the refresh step and the limits | not done; needs the user |
| TF50.2 | Amend the spec's Exploration section | not done |
| TF50.3 | Track map freshness in the node | not done |
| TF50.4 | The ending rule | not done |
| TF50.5 | Telemetry | not done |
| TF50.6 | Write the tests | not done |
| TF50.7 | Sim and robot run | not done |

Results of runs and measurements: `process/04-tasks/results/TF50-results.md`.

## TF50.0 — Find how the node can learn a scan was added

**Description**: Read slam_toolbox's Kilted source and list what it
publishes or serves when a scan is added to the pose graph. Compare with
diffing `/map` and with `slam_manager` reporting it. For each: delay, cost
on the Pi, and whether it works when the explorer runs on the VM.

Also count, on the recorded runs (`thu11`, `fri01`, `base2`–`base4`), how
many reached goals moved the robot under 0.3 m, to say whether raising
`min_goal_dist_m` or lowering `xy_goal_tolerance` would remove the case
without any new code.

Record the findings in the results file and the recommendation in the
feature file. No robot needed.

**Test**: none; an investigation.

## TF50.1 — Settle the refresh step and the limits

**Description**: With the user, from TF50.0: what the robot does to make the
map fresh (wait, a short move, or nothing but a different outcome), how many
tries, and the outcome reported when it gives up.

**Test**: none; the decisions shape TF50.4.

## TF50.2 — Amend the spec's Exploration section

**Description**: `spec.md`, *Exploration*, *Ending*: the rule from TF50.1,
and the new telemetry fields under *Telemetry*.

**Test**: none; a document change.

## TF50.3 — Track map freshness in the node

**Description**: The node records where the robot was when slam last added a
scan, by TF50.0's method, and answers "has a scan been added since the robot
last moved". The decision itself is a ROS-free function.

**Test**: a move with a scan after it reads fresh; a move with none reads
stale; no move since the last scan reads fresh.

## TF50.4 — The ending rule

**Description**: In `handle_no_target`: when patience runs out and the map
is stale, take TF50.1's refresh step and reset the count, up to the agreed
number of tries. A fresh map ends the run as today.

**Test**: with mocked ROS, patience running out on a stale map does not end
the session and requests the refresh; on a fresh map it ends as today; after
the last try it ends with the agreed outcome.

## TF50.5 — Telemetry

**Description**: `no_frontier` and `session_end` rows carry whether the map
was fresh and how many refresh tries were made.

**Test**: the rows carry the fields in both cases.

## TF50.6 — Write the tests

**Description**: The tests named in TF50.3 to TF50.5, written once the
behaviour has settled.

**Test**: the full suite passes.

## TF50.7 — Sim and robot run

**Description**: F50's *How to Demo* in sim, then once on the robot. Manual:
it moves the robot. Record both in the results file.

**Test**: by hand, against F50's expected output.
