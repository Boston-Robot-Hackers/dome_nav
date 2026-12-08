# TF49 Frontier cleanup, for Feature F49

**Date Created:** 2026-12-08

Implements F49. Steps TF49.0 to TF49.6 run offline on recorded maps; only
TF49.7 moves the robot.

## Status

| Step | Title | Status |
|---|---|---|
| TF49.0 | Amend the spec's Exploration section | not done |
| TF49.1 | Choose the distance and pocket size on pictures | pictures drawn for five robot maps (2026-12-08, `scratchpad/tf49/`, see `index.md`); sim maps not on the robot; awaiting the user's choice |
| TF49.2 | Settle narrow openings and the clearance-floor overlap | not done |
| TF49.3 | The cleanup in the frontier finder | not done |
| TF49.4 | Markers and telemetry | not done |
| TF49.5 | Replay the recorded runs | not done |
| TF49.6 | Write the tests | not done |
| TF49.7 | Robot run | not done |

Results of runs and measurements: `process/04-tasks/results/TF49-results.md`.

## TF49.0 — Amend the spec's Exploration section

**Description**: Add the cleanup to `spec.md`, *Exploration*: what is
dropped, that it works on the explorer's copy of the map only, and the
parameters with their defaults. Written after TF49.1 and TF49.2, so the
numbers are the agreed ones.

**Test**: none; a document change.

## TF49.1 — Choose the distance and pocket size on pictures

**Description**: With `scratchpad/frontier_cleanup_trial.py`, draw before and
after for `base2`, `base3`, `base4`, `thu11`, `fri01` and the two sim maps
at several distances (0.05 to 0.20 m) and pocket sizes. The user picks.

The choice must keep alcoves A and B and the open edge beside B on `base4`,
keep both real frontiers on the sim maps, and remove the furniture and wall
leaks. Record the pictures' link and the choice in the results file.

**Test**: none; the chosen values and maps become fixtures for TF49.6.

## TF49.2 — Settle narrow openings and the clearance-floor overlap

**Description**: Two decisions, recorded in the feature file:

- what happens to a frontier in a gap narrower than twice the distance
  (drop it, or keep it in a list for the map builder);
- whether `keep_clearance_floor` stays as it is, given a similar test now
  runs earlier. Read both and compare their distances on the recorded maps.

**Test**: none; the decisions shape TF49.3.

## TF49.3 — The cleanup in the frontier finder

**Description**: In the ROS-free frontier code, before clustering: fill
small enclosed unknown pockets on a copy of the map, drop frontier cells
near an occupied cell, and keep only cells on floor reachable from the
robot. New tuning fields with the agreed defaults, and one field to turn the
cleanup off.

Time it on the Pi on the largest recorded map; a pick takes 0.14 s today and
must stay well under a 1 s tick.

**Test**: on a small hand-drawn grid, a wall with a one-cell hole yields no
frontier; a closed room with an unknown blob inside yields none; an open
doorway onto unknown yields one cluster; with the cleanup off, all three
behave as today.

## TF49.4 — Markers and telemetry

**Description**: `/explore/markers` draws the surviving clusters. The
`goal_sent` and `no_frontier` rows record how many cells each cleanup step
dropped, beside the existing `dropped` counts.

**Test**: the marker points equal the cleaned clusters' cells; the telemetry
row carries the three counts.

## TF49.5 — Replay the recorded runs

**Description**: Replay `base2`, `base3`, `base4`, `thu11` and `fri01` with
the cleanup off and on. Record in the results file: how many picks change
and by how far, whether any run would end earlier, and whether any goal the
live run reached is no longer offered. The replay skips look goals.

**Test**: with the cleanup off, the replay reproduces every recorded goal.

## TF49.6 — Write the tests

**Description**: The tests named in TF49.3 to TF49.5, written once the
values and decisions have settled.

**Test**: the full suite passes.

## TF49.7 — Robot run

**Description**: One run on the robot with the cleanup on, the user watching
the map page. Manual: it moves the robot. Record the run and the user's
verdict on the dots in the results file.

**Test**: by hand, against F49's expected output.
