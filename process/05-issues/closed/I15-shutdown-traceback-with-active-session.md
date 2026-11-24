# I15 Traceback when the explorer is stopped during a session

**Status: fixed 2026-11-23** (reproduced and verified locally on an isolated
ROS domain).

## Symptom

Stopping the VM-side launch during an exploration session printed:

```
[ERROR] [explore_manager.action_server]: Error raised in execute callback:
Failed get goal status array: feedback publisher is invalid ...
  File ".../explorer_manager_node.py", line 297, in execute_explore
    goal_handle.abort()
rclpy._rclpy_pybind11.RCLError: ...
```

That breaks the stack's clean-stop rule (`dome2/stack/launch_conventions.md`,
*Runtime behaviour*).

## What was checked

- **Reproduced** with the explorer alone on `ROS_DOMAIN_ID=77`: start a
  session with `ros2 action send_goal`, then SIGTERM the node.
- **Cause:** on SIGTERM rclpy's signal handler shuts the context down first.
  `execute_explore`'s loop then exits and calls `goal_handle.abort()`, whose
  status broadcast needs the now-invalid context and raises.
- **Just not calling `abort()` doesn't help:** rclpy then aborts the goal
  itself ("Goal state not set, assuming aborted") and hits the same error
  ("exception was never retrieved").
- **rclpy's `_update_state` sets the goal state before broadcasting**, so
  after the exception the goal is already terminal locally.

## Fix

New `abort_at_shutdown`: call `abort()` and catch `RCLError`, logging one
info line. The goal is terminal, so rclpy doesn't abort it again. The
remaining `Failed to send result response` / `rosout` lines are rclpy
reporting the dead context; they appeared before the fix too and nothing
can publish after SIGTERM.

## Tests

`test_execute_explore_survives_abort_after_shutdown` (fails on the old code).

## Side finding

`explore_telemetry.telemetry_dir()` hard-codes `~/.dome/telemetry` instead of
following `DOME_HOME` like the map paths do. Minor; noted here, not fixed.
