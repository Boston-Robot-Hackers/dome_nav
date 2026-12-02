# TF43 `domelog` plug-in: report, filters, replay (F43)

**Date Created:** 2026-12-02

## Status

| Step | Title | Status |
|---|---|---|
| TF43.0 | Settle the output prototypes | not done (A and C shown, not yet agreed) |
| TF43.1 | `report`: movement, clearances, flags | not done |
| TF43.2 | `filters`: per-cluster rejection counts | not done |
| TF43.3 | The plug-in module | not done |
| TF43.4 | Tests | not done |
| TF43.5 | Spec and notes | not done |

## TF43.0 — Settle the output prototypes

**Description**: Agree prototypes A and C with the owner before any code.
Both are from run `f41full3-3`. Open points: the flag wording, the
thresholds for `barely moved` and `never moved`, and whether nine fully
rejected clusters are folded into one line as shown.

**Test**: none; an agreement.

### Prototype A: `report`

```
run 2026-12-02 07:05:18 -> 07:11:19 (361 s)  map f41full3  outcome NO_TARGETS_BLOCKED
goals 11: 7 reached, 4 stuck    session_end rows: 3 (expected 1)
clearance floor 0.22 m (robot_radius 0.17 + margin 0.05)

goal  sent      status   elapsed dist_m moved_m start_clr goal_clr flags
   1  07:05:19  reached     7.3   1.24   0.72     0.88     0.99
   2  07:05:27  reached    27.5   1.99   1.96     0.73     0.72
   3  07:05:55  reached    20.2   2.98   2.97     0.67     1.32
   4  07:06:16  stuck      27.8   1.12   0.17     0.50     1.06   barely moved
   5  07:06:45  reached    23.2   1.51   1.31     0.41     0.67
   6  07:07:09  reached    28.6   1.97   1.86     0.50     0.64
   7  07:07:38  reached    12.2   0.72   0.63     0.38     0.33
   8  07:07:51  stuck      45.8   7.03   3.38     0.32     0.70   jump
   9  07:08:38  stuck      41.8   2.68   1.90     0.34     0.31
  10  07:09:21  reached    51.9   2.94   3.02     0.40     0.47   revisit
  11  07:10:14  stuck      20.8   3.53   0.02     0.20     0.19   never moved; start<floor; goal<floor
```

### Prototype C: `filters --goal 11`

```
map at goal 11 pick (07:10:14)  84 clusters: 67 too small, 17 large   blacklist 3
cluster centre   cells blacklist too_near low_clearance kept  max_clr_m
( 1.72,  2.75)     63       18       25            17     3     0.37
( 0.86, -1.24)     52        0        0            24    28     0.44
(-1.87, -1.22)     27        0        0            16    11     0.36
(-1.56, -1.94)     26        0        0            14    12     0.31
(-2.80,  1.44)     22        0        0            17     5     0.29
( 2.00, -1.54)     16        0        0             6    10     0.35
(-5.38,  7.74)     12        0        0            11     1     0.22
( 0.99,  2.12)     10       10        0             0     0     0.27
 ... 9 more large clusters, every cell low_clearance (max_clr 0.12-0.20)
kept: 70 cells in 7 clusters
note: 30 no_frontier ticks follow (07:10:35 -> 07:11:19), yet 70 cells pass the map filters.
      The rejection happened after them (costmap check) and is not recorded.
```

## TF43.1 — `report`: movement, clearances, flags

**Description**: Extend `build_report` in `dome_nav/explore_report.py` with
the columns and header lines of prototype A. Clearances use the map in the
matching decisions row and `clearance_field`. With no decisions file the
clearance columns are blank, as the jump column is today.

**Test will check**: on a small fixture run, `moved_m` is the distance
between the pick's robot position and the result's; `start_clr` and
`goal_clr` match hand-computed values on a tiny map; each flag appears at
its threshold and not below it; three `session_end` rows are counted; no
decisions file gives blank clearance columns.

## TF43.2 — `filters`: per-cluster rejection counts

**Description**: A pure function, in a new module, from one decisions row
to prototype C's rows. It uses the package's own `find_frontier_clusters`
and the cell filters the live pipeline uses, so the counts cannot drift from
the live rules. The trailing note is added when the telemetry shows
`no_frontier` ticks after that pick.

**Test will check**: on a tiny map with one cluster near a wall, one near
the robot and one on the blacklist, each cluster's cells are counted under
the right filter; a cluster under `min_frontier_size` is counted as too
small and not listed; `kept` matches the cells the live pipeline scores for
the same row.

## TF43.3 — The plug-in module

**Description**: `dome_nav/domelog_plugin.py` lists `report`, `filters` and
`replay` in the shape `dome_telemetry` TF04.5 expects. No import from `dome_telemetry`.
`tools/explore_report.py` and `tools/explore_replay.py` stay as entry
points over the same functions.

**Test will check**: the module lists three commands with help lines; each
command called on fixture paths returns the same text as its function; the
module imports without `dome_telemetry` or `rclpy` present.

## TF43.4 — Tests

**Description**: Write the tests named in TF43.1–TF43.3 once the outputs
have settled. Run `python3 -m pytest test/`.

## TF43.5 — Spec and notes

**Description**: Update `process/02-doc/spec.md` (*Telemetry* and the
tested-without-rclpy list) and `process/02-doc/notes.md` (*Exploration
control*) for the new commands.

**Test**: none; documentation.
