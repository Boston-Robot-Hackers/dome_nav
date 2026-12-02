# TF45 results

Run results and measurements for `TF45-record-why-runs-end.md`, by step.

## TF45.1 — One `session_end`, no tick after it (I29)

**Result 2026-12-02: cause confirmed.**

- **A slow tick overlaps itself.** The 1 Hz tick timer is in a reentrant
  callback group under a multi-threaded executor, so a tick that takes
  longer than a second runs again on another thread.
- **Probe** (isolated ROS domain, a 1 Hz timer whose callback sleeps 2.5 s):
  7 calls in 8 s, **up to 3 running at once**. Run `f41full3-3` wrote three
  `session_end` rows.
- Each overlapping tick counted the no-target streak and reached the
  end-of-session path by itself. That also explains ticks 15 and 16 against
  a patience of 14.
- I29's theory (the timer is not stopped) was not the cause: a tick that
  starts after the session ends already returns at once.

**Fix:**

- A tick that finds the previous one still running returns at once.
- `stop_exploring` acts only on a running session, under a lock, because the
  tick and the action's cancel path run on different threads.

Both regression tests fail on the old code.

## TF45.5 — Measure the cost on the Pi

**Result 2026-12-02** (`dome-R1`, idle, load 0.4; 20 repeats):

| | Value |
|---|---|
| Grid | 199 × 239 cells, the last map of `f41full3-3` |
| Time to encode one snapshot | 2.4 ms median, 2.9 ms worst |
| Size of one line | 11.9 kB (map 2.9 kB, costmap 8.5 kB) |

- **The costmap was synthetic:** lethal on occupied cells with an
  exponential fall-off, since no real costmap is recorded yet. A real one
  may compress differently. TF45.8 gives the real figure.
- **Measured on an idle Pi.** Under the full stack it will be slower, but
  it is far under the 50 ms limit, so `failures` stays the default.
- At that size, a run like `f41full3-3` (4 failed goals, 2 streaks) writes
  about 100 kB of snapshots.

## TF45.6 — Tests

**Result 2026-12-02:** `python3 -m pytest test/ -m "not manual"`: 456
passed (425 before F45, 31 new). Ruff clean on the changed files.

## TF45.8 — Robot run with the bag

**Result 2026-12-02 (robot, `f45run1`, options `d sl n e`):** 205 s, 9
goals, ended `NO_TARGETS_BLOCKED` (`wedged`). Bag `~/bags/f45run1` (27 MB),
load log `~/.dome/sar/sar-2026-12-02-f45run1.log`.

### F45's own checks

| Check | Result |
|---|---|
| `session_end` rows | **1** (three in `f41full3-3`) |
| Ticks after the end | none |
| `rejected` on every `goal_sent` row | yes, all empty: nothing was rejected in this run |
| Snapshots | 4: goal 3 (stuck), goals 7, 8, 9 (aborted) |
| Real snapshot size | 6.2–8.1 kB a line (the estimate was 11.9 kB) |
| Map saved at session end (TF44.6) | yes: `map_saved` at 12:39:07.6, 0.1 s after `session_end` |

- **No `no_frontier` row occurred,** so that row's `rejected` list and the
  two no-target triggers were not exercised on the robot.
- **The save at shutdown was not checked:** the launch was still up when
  this was written.
- **Load was lower than this morning's run,** bag included: one-minute load
  mean 2.3, peak 3.2, against 3.3 and 6.9 for `f41full3-3`.

### Outcome

5 reached, 1 stuck, 3 aborted. Jumps 2 (goals 4 and 7, 5.1 and 5.5 m),
revisits 2.

### Why it ended: start occupied, now seen in the costmap

- Goals 7, 8 and 9 aborted with planner error 205, *"Start occupied"*, at
  (-2.43, 3.96). Goal 7 failed after 31.7 s of driving; 8 and 9 at once.
- **The snapshot shows the cause.** In the global costmap the robot's own
  cell costs **99 (inscribed)**. A small obstacle, 3 × 2 cells (15 × 10 cm)
  in the SLAM map, lies **0.10 m from the robot's centre**, inside the
  0.17 m `robot_radius`.
- **The local costmap disagreed.** In the bag its centre cell stayed 0 for
  the whole of goal 7, with cost 99–100 within 0.2 m. So the controller
  drove the robot to a place the global planner then refused to start from.
- **The robot touched nothing** (owner, watching the run). The data agrees:

  | Source | Nearest lethal cell from the robot's centre |
  |---|---|
  | Local costmap (live lidar), at the abort | 0.23 m |
  | Global costmap (SLAM map only), same moment | 0.09 m |

- **So the SLAM map puts the object about 14 cm nearer the robot than the
  lidar sees it.** The global costmap has only the static layer; it has no
  live obstacle layer to correct it. Whether the map cells are smeared or
  the map-to-odom pose is off is not established.
- **The inflation radius is not what blocked the start.** Cost 99 comes
  from `robot_radius` (0.17 m), not from `inflation_radius` (0.20 m global,
  0.25 m local). At 0.09 m the start is refused whatever the inflation
  radius is.
- **The object is a thin flat leg, about 2 × 8 cm** (owner). The map shows
  it as 3 × 2 cells, 15 × 10 cm.
- **Last scan before the abort, laid over the map** (bag, `/scan` and
  `/tf`):
  - the lidar sees three small clusters round the robot, at 0.24, 0.25 and
    0.42 m: legs;
  - **the map's leg lies about 13 cm from the nearest cluster** the lidar
    sees, and towards the robot;
  - a second cluster, 0.25 m away, has **no occupied map cell** within
    0.3 m of the robot;
  - wall points sit a median 7 cm from the nearest occupied map cell.
- **Reading:** part of the error is general (walls 7 cm off, more than the
  5 cm cell explains), and part is this leg, drawn fat and in the wrong
  place. One scan; not separated further.

- **Goal 7 was a jump** (5.5 m) across the room, and it passed this object.
- **The goal cell of goals 7–9 is unknown (-1) in the global costmap.** The
  node rejects only cost 99 and above, so an unknown cell passes. Not the
  cause here, but worth a look in stage R.

### The stall in goal 3: the controller commanded zero

- Goal 3 ended `stuck` after 33.8 s, 0.9 m short.
- **From the bag: `/cmd_vel` was zero from 12:36:40 to 12:37:02,** 22 s, and
  odometry agrees. The motors did what they were told; the controller
  (MPPI, `nav2_params_explore_real.yaml`) asked for nothing.
- At that spot the map clearance was 0.26 m, the robot's own cell was free
  in both costmaps, and inscribed cost began two to three cells away.
- So this stall is **not** a start-occupied wedge. It is the controller
  finding no move it accepts next to an inflated obstacle. **Why it finds
  none is not established.**
- This is the first direct evidence for I21. The stalls in `f41full3-3`
  looked the same from outside.

### What this means for stage R

- **R1 is confirmed as a real cause** (one run): the robot ends up with its
  own cell inscribed in the global costmap.
- **A second cause is now separate from it:** the controller stops near an
  obstacle while the robot's cell is still free.
- **R2 was not exercised:** no candidate was rejected and the ending was not
  a no-target one.
