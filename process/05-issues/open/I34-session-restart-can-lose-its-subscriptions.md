# I34 A session started just as the last one ends can run with no map or TF subscriptions

**Date Created:** 2026-12-08

**Severity:** low (a window of milliseconds; never seen)

## Symptom

None seen. Found by reading the code on 2026-12-08, while diagnosing the
flaky `test_explore_tick_survives_concurrent_executor_spin`.

## What the code does

- **`stop_exploring` changes `state` before it tears down**
  (`explorer_manager_node.py:902-916`). Under `stop_lock` it sets `state` to
  the new value. Outside the lock, on the tick thread, it then calls
  `stop_tf()` and `stop_grids()`.
- **The action thread sees the new state at once.** `execute_explore`
  (`:363-365`) succeeds the goal as soon as `state` is not `EXPL`, and
  clears `active_goal_handle`.
- **A new goal sent in that moment is accepted**, and `start_session` calls
  `start_tf()` and `start_grids()`. Both return early when `tf_listener` or
  `map_sub` is not yet `None` (`:945`, `:966`).
- **The tick thread then finishes its teardown** and destroys them. The new
  session is in `EXPL` with no `/map`, costmap or TF subscription: no pose,
  and a cached map that never changes.

## What has been checked

- The four code facts above, by reading. **The interleaving itself has not
  been reproduced.**
- The test starts sessions from one thread while ticks end them on another,
  so it crosses this window, but it only looks for raised errors. This
  fault raises nothing.
- What the robot would do in that state is **unverified**. Likely the
  session ends "no goals left" on its stale map, or waits on `no_tf`.

## Latest theory

dome_mission would have to send the next `ExploreArea` goal within the few
milliseconds the rest of `stop_exploring` takes, so a hit is unlikely.

**Fix, either of:**

- tear down before `state` leaves `EXPL`, inside `stop_lock`;
- have `start_session` take `stop_lock`.

A fix gets a test that holds the teardown open and starts a session in the
gap.

## Related, lower

`main()` uses `rclpy.spin(node, executor)`, which never shuts the executor
down, so `destroy_node()` and the telemetry close can run while a pool
thread is still inside `explore_tick`. The likely result is a traceback at
exit. Unverified on the robot.
