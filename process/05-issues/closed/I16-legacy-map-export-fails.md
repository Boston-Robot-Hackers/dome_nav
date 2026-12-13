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

## Update 2026-11-30 — intermittent, not constant

`~/.dome/slam_maps/` on the robot has `.pgm`/`.yaml` for `n2302` and `n2304`
(2026-11-23) and for older runs, but not for `n2301`, `n2303`, `n2305` or
`f38demo`. So the export fails on some runs only, which fits the timing
theory above.

## Triage (2026-12-12): do now, before F55

**All 26 maps on the robot compared, picture against pose graph:**

- **Missing:** `f112`, `clutter_test4`.
- **Older than the pose graph, with no warning to whoever reads it:** `f11b`
  (38 min), `base1` (27 min), `f11f` (12 min), `f11c` (8 min). No room files
  have been made from these.
- The other 20 match.

**Likely cause, the timing part unproven:** slam's service starts a separate
`map_saver_cli` for each export. It gives up after about 2 s without a map.
*"Failed to spin map subscription"* is in the robot's logs 13 times.

**Decided (user):** `slam_manager` writes the `.pgm` and `.yaml` itself from
the `/map` it already receives. No second program, no timeout. A chore with a
test; compare the output with a file the current tool wrote.

**Before F55,** whose regular save would otherwise start that program every
minute.

## Fix written 2026-12-12, not committed

`slam_manager` writes both files itself (`dome_nav/map_files.py`), straight
after each pose-graph save.

- **A test grid matches `map_saver_cli` byte for byte,** both files. The grid
  holds every value from -1 to 100.
- **The stale pictures had a second cause, read from the code:** at shutdown
  the export was a request that nobody waited for.

Left: check on the robot (run sheet in dome2).

## Checked on the robot, 2026-12-12

The picture was there and no older than the pose graph in all **22 cycles
where slam worked** (runs listed in I36). Left: commit and close.

**Closed 2026-12-13.** Fixed and checked on the robot.
