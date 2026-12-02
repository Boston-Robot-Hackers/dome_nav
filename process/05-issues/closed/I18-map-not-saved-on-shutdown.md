# I18 The map is not saved on shutdown — only the first-map save survives

**Priority**: Low (lowered 2026-11-24; parked, not being worked).

## Symptom

2026-11-23 robot runs `n2302`–`n2305`: each map's `.posegraph` / `.data`
still has the timestamp of the **first** save (seconds after launch), never
a later one. `n2302` explored ~56 m² after 19:18, but its files are from
19:18:18, so that exploration is lost. Every exploration session loses
everything mapped after the first `/map` message.

## What was checked

- **File times:** `n2302` 19:18:18 (launch 19:17), `n2303` 19:33:45,
  `n2304` 19:35:54, `n2305` 19:38:58 — each within ~15 s of its launch.
- **slam_manager's log at the `n2302` stop (19:33:06):**

  ```
  [ERROR] Unable to start transition 7 from current state (12, 'shuttingdown')
  ```

  and no "Pose graph saved" line after it. I13 recorded this message as a
  "separate, harmless problem"; it is not harmless.
- **The shutdown path:** `on_shutdown` → `save_map_sync`, which calls
  `/slam_toolbox/serialize_map` and spins until the reply. `main()` catches
  `ExternalShutdownException` (commit `61befd9`), then calls
  `node.trigger_shutdown()`.

## Theory (unverified)

Same family as I15. On SIGTERM, rclpy's signal handler shuts the context
down first; on Kilted that appears to start the lifecycle shutdown
transition itself (state 12, `shuttingdown`), so `main()`'s own
`trigger_shutdown()` is refused — the logged error. Either way,
`save_map_sync` runs after the context is gone, so the `serialize_map`
service call can't be made and the save silently doesn't happen.

## Plan

1. **Reproduce locally** on an isolated `ROS_DOMAIN_ID` (as for I15):
   slam_toolbox + slam_manager with a stub `/map`, SIGTERM, check whether
   the posegraph is rewritten.
2. **Fix direction:** save while the context is still alive. Candidates:
   - save when an exploration session ends (`EXPLORED_DONE` /
     `NO_TARGETS_BLOCKED` / `STOPPED`) — spec open decision 5;
   - periodic saves (F16/F24 history: removed once for CPU, revisit);
   - handle SIGINT/SIGTERM ourselves so the save runs before rclpy shuts
     the context down.
3. **Regression test** for the chosen path.

Related: I16 (legacy `.pgm`/`.yaml` export, intermittent), I13 (where the
error was first logged and mislabelled harmless).

## Closed 2026-12-02 — fixed by F44

- **Reproduced** on an isolated ROS domain with a stand-in for
  `slam_toolbox`: with SIGINT or SIGTERM the old code made no save at stop
  and logged the transition error.
- **Cause, confirmed:** rclpy's signal handler shuts the context down first,
  which finalizes the lifecycle node; `main()`'s `trigger_shutdown()` is then
  refused and `on_shutdown`, which holds the save, never runs. So the theory
  above was close: it is not that the save runs on a dead context, it never
  runs at all.
- **Fix:** `slam_manager_node` handles the signals itself, and the explorer
  also asks for a save at every session end.
- **Not yet checked on the robot** with the real `slam_toolbox` (TF44.6).

Detail: `process/03-features/done/F44-save-map-at-session-end.md`.
