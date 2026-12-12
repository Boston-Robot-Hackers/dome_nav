# TF55 Save the map regularly while it changes, for Feature F55

**Date Created:** 2026-12-12

## Status

| Step | Title | Status |
|---|---|---|
| TF55.0 | Measure a save; check a cut-off save | not done |
| TF55.1 | Regular save in `slam_manager` | not done |
| TF55.2 | Spec and notes | not done |
| TF55.3 | Tests | not done |
| TF55.4 | Live check on the robot | not done |

## TF55.0 — Measure a save; check a cut-off save

**Description**: With slam running on an existing large map, time the save
service, and watch the Pi's CPU and the EKF's "Failed to meet update rate"
messages during it. Find out whether slam writes over the old files in place.
Settle F55's open questions with the user.

**Test**: none; a measurement. Results go in `results/TF55-results.md`.

## TF55.1 — Regular save in `slam_manager`

**Description**: Add the timer and its parameter, the check that the map's
content changed, and the guard against two saves at once. If TF55.0 shows
that a cut-off save can destroy the old copy, save under a temporary name and
rename.

**Test** (written in TF55.3): a changed map is saved at the interval; an
unchanged one is not; no second save starts while one runs; a failed save is
tried again at the next interval; 0 switches it off.

## TF55.2 — Spec and notes

**Description**: Add the regular save to the spec's *Save timing*, and the
parameter to `tunable_parameters.md`.

**Test**: none; documents.

## TF55.3 — Tests

**Description**: Write the tests listed under TF55.1 in
`test/test_slam_manager.py`, once the behaviour has settled.

## TF55.4 — Live check on the robot

**Description**: Run F55's demo on the robot. It can share a drive with F37
or F54.

**Test**: none automatic; needs the robot.
