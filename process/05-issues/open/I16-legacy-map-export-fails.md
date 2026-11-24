# I16 The .pgm/.yaml map export fails; only the posegraph is saved

## Symptom

Live run 2026-11-23, map `n2301`: `~/.dome/slam_maps/` got only
`n2301.posegraph` and `n2301.data`. No `.pgm` / `.yaml`, which nav mode's
`map_server` needs.

## What was checked

- `slam_manager_node` serializes the pose graph, then calls
  `/slam_toolbox/save_map` for the legacy export (`export_legacy_map`, on by
  default).
- The `map_saver_cli` log for that call:

  ```
  Saving map from 'map' topic to '/home/pitosalas/.dome/slam_maps/n2301' file
  [ERROR] Failed to spin map subscription
  ```

  2.4 s after it started, then it shut down. `slam_manager` only logs a
  warning on a failed export, so nothing else surfaced.

## Theory

`map_saver_cli` waits a fixed time for one `/map` message and gives up. The
first export runs right after the first map arrives, when slam_toolbox's
`/map` may not yet be republished, or its QoS doesn't match the saver's
subscription. Not yet checked: whether a later export (on clean shutdown)
succeeds, and what QoS slam_toolbox publishes `/map` with on Kilted.
