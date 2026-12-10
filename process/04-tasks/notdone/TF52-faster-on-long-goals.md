# TF52 Drive faster on long goals, for Feature F52

**Date Created:** 2026-12-10

## Status

| Step | Title | Status |
|---|---|---|
| TF52.0 | Settle the robot's fast speed, the rule's shape, fixed or falling | not done |
| TF52.1 | Raise the sim's caps | not done |
| TF52.2 | The explorer sets `speed_limit` per goal | not done |
| TF52.3 | Compare on the `house` sim | not done |
| TF52.4 | Robot params and the collision monitor | not done |
| TF52.5 | Write the F52 test suite | not done |
| TF52.6 | Demo on the robot | not done |

## TF52.0 — Settle the decisions

**Description**: Settle F52's three decisions with the user. Check that
Kilted's controller_server subscribes to `speed_limit` and whether the
velocity smoother caps after it.

**No code before this step is approved.**

**Test**: none — decisions.

## TF52.1 — Raise the sim's caps

**Description**: Raise dome2's `dome3_sim.urdf` DiffDrive cap and the sim
Nav2 params (MPPI `vx_max`, smoother `max_velocity`) to the fast speed.
The URDF change is a dome2 commit.

**Test**: dome2's sim URDF test checks the DiffDrive cap is at least the
sim Nav2 cap. On the VM, a long Nav2 goal reaches the fast speed on
`/odom`.

## TF52.2 — The explorer sets `speed_limit` per goal

**Description**: A pure function from goal distance to speed, with its
tuning as explorer parameters, and the explorer publishing the limit as it
sends each goal.

**Test**: unit tests of the rule (near, far, between, and the parameter
bounds), and that a sent goal publishes one limit.

## TF52.3 — Compare on the `house` sim

**Description**: Explore `house` with the rule off and on; record total
time, goals reached and failures in `results/TF52-results.md`.

**Test**: manual on the VM.

## TF52.4 — Robot params and the collision monitor

**Description**: Raise the robot's caps to the fast speed decided in
TF52.0. Check the collision monitor's look-ahead at that speed.

**Test**: dome_nav's params tests (each cap at least the rule's fast
speed). Collision check: manual, on the robot.

## TF52.5 — Write the F52 test suite

**Description**: Collect and finish F52's tests; run `pytest test`.

**Test**: this task is the test suite.

## TF52.6 — Demo on the robot

**Description**: F52's demo on the robot. Record the run in the results
file.

**Test**: manual only; it moves the robot.
