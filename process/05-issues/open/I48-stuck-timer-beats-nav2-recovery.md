# I48 The explorer gives up on a goal before Nav2 tries to recover

**Priority**: not set

**Date Created:** 2026-12-17

## Symptom

`STUCK_T_S` is 20 s. Its comment said this was above Nav2's progress checker (10 s), so that
Nav2's recovery runs first. `movement_time_allowance` is **30 s** in
`nav2_params_explore_real.yaml` and in the sim's file, so for a robot standing still the
explorer always cancels first.

## What was checked

- In the saved telemetry, `stuck` ended 63 of 371 goals and took 32 of about 114 goal
  minutes. The shortest was 20.1 s, the median 21.0 s.
- `~/.ros/log` holds 134 "Failed to make progress" lines, so recovery has run at some
  time. Their dates were not worked out.
- Not tested on the robot.

## Next

**Decide, with a robot run:** lower Nav2's allowance to 10 s, or keep the order and have the
explorer do its own recovery. Nav2's recovery backs up and spins, which may or may not help
in I40 and I45.

Related: I40, I45.
