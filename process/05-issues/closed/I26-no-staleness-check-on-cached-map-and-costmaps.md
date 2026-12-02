# I26 No staleness check on the cached `/map` and costmaps

**Priority**: Low

**Date Created:** 2026-12-02

## Symptom

The explorer keeps the last `/map` and global costmap message it received
(`explorer_manager_node.py`, `latest_map` and `latest_global_costmap`) and
uses them on every tick without checking their age. If SLAM or a costmap
stops publishing, goals are picked from old data with no warning.

## What was checked

Code reading only. Not seen to cause a fault in a recorded run.

## Latest theory

Warn, and skip the tick, when either message is older than a limit. Decide
the limit from the publish rates. Related: the telemetry design's snapshot
records would show the age of the data behind each decision.

## Closed 2026-12-02 — never observed

Not moot, but found by code reading only and never seen to cause a fault.
The snapshot records planned in the telemetry design
(`dome_telemetry/process/02-doc/design-telemetry.md`, stage 4) would show
stale data behind a decision. Reopen if it is seen.
