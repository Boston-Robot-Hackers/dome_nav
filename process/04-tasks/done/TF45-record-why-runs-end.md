# TF45 Record why a run ends, scorer stage A4 (F45)

**Date Created:** 2026-12-02

## Status

| Step | Title | Status |
|---|---|---|
| TF45.0 | Agree the record shapes | done (2026-12-02) |
| TF45.1 | One `session_end`, no tick after it (I29) | done (2026-12-02) |
| TF45.2 | Open the telemetry file on first write | done (2026-12-02) |
| TF45.3 | `rejected` list on telemetry rows | done (2026-12-02) |
| TF45.4 | Snapshot sidecar and `costmap_snapshots` | done (2026-12-02) |
| TF45.5 | Measure the cost on the Pi | done (2026-12-02) |
| TF45.6 | Tests | done (2026-12-02) |
| TF45.7 | Spec, notes, design notes | done (2026-12-02) |
| TF45.8 | Robot run with the bag | done (2026-12-02) |

## TF45.0 — Agree the record shapes

**Description**: Agree the two shapes below with the owner before code.
They are what the analyzer and stage R will read.

**Test**: none; an agreement.

### Proposed `rejected` field

```json
{"source": "explore", "event": "no_frontier", "stamp": "…", "reason": "filtered",
 "tick": 1, "patience": 14, "blacklisted": 0, "raw_clusters": 86,
 "too_small": 72, "large_clusters": 14, "all_cells_out_of_range": 0,
 "rejected": [
   {"xy": [0.75, -1.21], "why": "lethal", "cost": 100},
   {"xy": [1.95, -1.51], "why": "outside_costmap", "cost": null}
 ]}
```

### Proposed snapshot record (one line of `….snapshots.jsonl`)

```json
{"stamp": "…", "trigger": "goal_result:stuck", "goal_num": 11,
 "goal_xy": [0.80, -0.91], "robot_xy": [1.47, 2.53],
 "blacklist": [[-2.20, 4.90]], "rejected": [],
 "map_info": {"width": 199, "height": 239, "resolution": 0.05,
              "origin_x": -6.33, "origin_y": -3.43},
 "map_zlib_b64": "…",
 "costmap_info": {"width": 199, "height": 239, "resolution": 0.05,
                  "origin_x": -6.33, "origin_y": -3.43},
 "costmap_zlib_b64": "…"}
```

`trigger` is one of `goal_result:<status>`, `no_target_first`,
`no_target_last`, and `goal_sent` when `costmap_snapshots` is `all`.

**Agreed 2026-12-02** with the three choices in F45 (own file, ROS
parameter, global costmap only). `cost` is on the costmap topic's scale:
0–100, with 99 inscribed and 100 lethal. `no_target_last` is the tick the
streak's patience runs out on, which happens twice in a blocked ending
(before and after the one blacklist clearing).

## TF45.1 — One `session_end`, no tick after it (I29)

**Description**: Find why `stop_exploring` ran three times in `f41full3-3`
and why ticks 15 and 16 followed the first. Suspected: ticks overlap in the
reentrant callback group under the multi-threaded executor, so a tick
already past the state check finishes after the session has ended. Fix it
so a session ends once.

**Test will check**: a second end-of-session call writes no second
`session_end` and requests no second map save; a tick that starts after the
session has ended sends no goal and emits nothing; the regression case fails
on the old code.

## TF45.2 — Open the telemetry file on first write

**Description**: `TelemetryWriter` opens its file in the constructor, so a
launch stopped before any event leaves a zero-byte file. Open on the first
`write_row`, as `DecisionWriter` does. `close()` on a writer that never
wrote does nothing.

**Test will check**: no file exists after construction; it exists after one
row; closing an unused writer raises nothing and creates nothing.

## TF45.3 — `rejected` list on telemetry rows

**Description**: In `find_and_send_goal`, collect each candidate dropped by
the bounds check or the lethal check, with reason and cost, and put the
list on the `goal_sent` or `no_frontier` row that follows.

**Test will check**: a lethal candidate appears with `why` `lethal` and its
cost; one outside the costmap appears with `outside_costmap` and no cost;
the list is empty, not absent, when nothing was dropped; the goal that is
finally sent is not in the list.

## TF45.4 — Snapshot sidecar and `costmap_snapshots`

**Description**: A writer for `<stem>.snapshots.jsonl`, opened on first
write, reusing the decision record's map encoding. A new explorer
parameter `costmap_snapshots` (`failures`, `all`, `off`; default
`failures`); any other value is refused at startup. A missing costmap is
recorded as `null`, not skipped. A failed write logs a warning and does not
stop the run, as with the decision record.

**Test will check**: a snapshot is written on a stuck, aborted or timed-out
goal and not on a reached one; on the first tick of a no-target streak and
on the tick that ends it, not on the ticks between; `all` adds one per goal
sent; `off` writes nothing and creates no file; an unknown value raises; a
round trip decodes to the same map and costmap; no costmap gives `null`.

## TF45.5 — Measure the cost on the Pi

**Description**: Time one snapshot and size it, on the robot's Pi with a
map of the size of `f41full3` (199 × 239 cells). The compressed costmap
size is unmeasured. If one snapshot takes more than about 50 ms, say so
before `failures` is kept as the default.

**Test**: none; a measurement. Results go in
`process/04-tasks/results/TF45-results.md`.

## TF45.6 — Tests

**Description**: Write the tests named in TF45.2–TF45.4 once the record
shapes are settled. TF45.1 is a bug fix and gets its test with the fix. Run
`python3 -m pytest test/ -m "not manual"`.

## TF45.7 — Spec, notes, design notes

**Description**: `spec.md` *Telemetry* (the `rejected` field, the snapshots
file, the parameter); `tunable_parameters.md`; `notes.md` *Exploration
control*; mark A4 built in `design-pass1-scorer.md`; close I29.

**Test**: none; documentation.

## TF45.8 — Robot run with the bag

**Description**: F45's *How to Demo* on the robot, with the
exploration-failure bag. This is the diagnostic run agreed on 2026-12-02;
it also closes F44's TF44.6. Record what the new records say about the
ending and about any stall, in the results file and in I20 and I21.

**Test**: manual; record the result.
