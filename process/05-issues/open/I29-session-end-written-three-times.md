# I29 `session_end` is written three times and the explorer ticks after it

**Priority**: Medium

**Date Created:** 2026-12-02

## Symptom

Run `f41full3-3` (2026-12-02): the telemetry has three `session_end` rows
(07:11:17.957, 07:11:19.352, 07:11:19.774) and the log has three
*"Exploration ended"* lines. `no_frontier` ticks 15 and 16 fall after the
first, although the patience limit is 14.

## What was checked

Read from the run's telemetry and explorer log only. The ending was
`NO_TARGETS_BLOCKED` after a blacklist clearing; whether other endings do
the same was not checked.

## Latest theory

The tick timer is not stopped by the first `stop_exploring`, so later
ticks reach the end-of-session path again. An action client such as
`dome_mission` may see more than one result. Fix planned as stage 2 of the
telemetry design (`dome_telemetry/process/02-doc/design-telemetry.md`), with
a test.
