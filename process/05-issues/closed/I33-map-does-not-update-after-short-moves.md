# I33 The map doesn't update after a short move or a turn, so exploration ends early

**Date Created:** 2026-12-04

## Symptom

Second exploration of map `f11b`, started just inside the doorway of I32. It
sent one goal, "reached" it, and ended `EXPLORED_DONE` 14 s later, next to a
large unexplored area. The user saw the lidar showing a distinct wall straight
ahead that never appeared on the map.

## What was checked

- **The map was frozen.** It did not change by one cell during the run or
  after it, though the robot had moved 0.36 m and turned 107 degrees.
- **The lidar does see the area.** With the robot standing there, all 68
  returns within 30 degrees of straight ahead land in unknown cells, at a
  median of 0.74 m. Of all 426 returns, 199 land in unknown cells.
- **slam is healthy:** active, not paused, `/scan` at 11 Hz, `/map` published.
- **Not the cause: dropped scans.** The Pi's log has occasional "queue is
  full" drops, often alongside EKF delays, but they are single scans; a 30 s
  sample had none. The pose graph showed no scan added after (-1.47, 2.70),
  though the robot was then 0.65 to 0.84 m from it.

## Cause

slam_toolbox (kilted branch source) checks movement twice, with different
limits and different reference points:

1. `shouldProcessScan` passes a scan once the robot is 0.45 m
   (`sqrt(0.8) * 0.5`) from the last scan that **passed this check**. Distance
   only; turning does not count.
2. Karto's `HasMovedEnough` then wants 0.5 m, or a 0.5 rad turn, from the last
   scan that was **added to the map**.

**A scan taken at 0.45 m passes the first and fails the second, but still
resets the first one's reference point.** The robot must then go another 0.45 m
from there. So without a turn, a scan is added about every 0.9 m, not 0.5 m.

The run's 59 scans show it: 20 gaps are 0.40 to 0.50 m, 22 are 0.80 to 1.00 m,
and only 6 lie between.

**It explains the frozen map.** Going through the doorway, the reset would have
happened near (-1.84, 2.95). That point is inferred, not logged. The three
places the robot stopped afterwards are 0.20, 0.43 and 0.41 m from it, all
under 0.45 m, so no scan got past the first check. Turning 107 degrees could
not help either.

**Confirmed by hand:** the user backed up further, beyond 0.45 m from that
point. slam added a scan at (-2.53, 3.03), the known area went from 48.5 to
49.5 m², and the missing wall appeared.

**The explorer's goals can be shorter than that.** The smallest goal distance
is 0.6 m and Nav2's `xy_goal_tolerance` is 0.5 m, so a goal can count as
reached after a move too short to update the map. Here the goal was 0.62 m away
and the robot moved about 0.33 m. The same map then offers no new goal: the
edges are too near, too close to a wall, or unreachable. The run ends.

## Proposed direction

1. **Set `minimum_travel_heading` to 0.0.** The second check then always
   passes, and scans are added every 0.45 m.
2. **Lower `minimum_travel_distance` to 0.3**, for a scan every 0.27 m. Both
   cost the Pi more scans to process and a larger pose graph, so watch the CPU
   and the EKF's "Failed to meet update rate" messages. Change the config and
   restart slam; the first check reads its limit only once.
3. **Don't end a run on a stale map.** If no scan has been added since the
   robot last moved, "no goals left" is not evidence that the area is
   explored.

**Status (2026-12-04):** 1 and 2 are in `mapper_params_online_async.yaml`, with
`test/test_slam_params.py`. Not yet run on the robot. 3 is open. A turn on the
spot will still add nothing.

I32's "drive up and look" needs this too: a look that only turns the robot
would add nothing to the map.

## Check on the runs after the change (2026-12-07)

Runs `f11c` (12-05 and 12-06), `f11d`, `f11d-2` and `base1`, 46 goal
decisions. The installed slam config dates from 2026-12-04 17:19, before all
of them.

- **The map kept up.** Wherever two decisions were 10 s or more apart, the map
  had changed, including after moves of 0.36, 0.50, 0.56 and 0.61 m. No run
  repeated `f11b-2`'s ending.
- **Decisions under 10 s apart saw the same map** (three cases, after moves of
  0.93, 1.15 and 1.54 m). `map_update_interval` is 10 s, so the explorer can
  pick a goal on a map up to 10 s old. This is the ground of the fresh-map feature (not yet filed; F48 is now
  the map builder).
- **Scan spacing not measured:** nothing here reads the pose graph.
- **EKF and dropped scans, daytime runs:** about as before the change (`f11d`:
  65 "Failed to meet update rate" in the session, median 0.07 s; 6 "queue is
  full").
- **The evening of 12-06 (`f11c-2`, `f11f`) was much worse:** 337 and 210 EKF
  messages in sessions of minutes, one update taking 23 s, and 30 dropped
  scans in 2 minutes. Those runs sent no goals. Cause not looked into.
- **Pi CPU not measured:** no `sar` record exists after 2026-12-02.
  **Measured 2026-12-08**, explorer on the VM, `sar -u 5`: run `base2`
  mean 29% busy, peak 67% (127 samples); run `base4` mean 31%, peak 91%
  (49 samples, with idle time either side of the run). `base3` has no
  record; `sar` was started after it ended. No figure from before the slam
  change was taken the same way, so this is a level, not a comparison.

Method: `ros` logs in `~/.ros/log` on the robot and the decision records;
session lengths are from file times, so rates per minute are rough.

## Evidence

On the VM: `~/.dome/telemetry/explore-2026-12-04-f11b-2.jsonl` and its
`.snapshots.jsonl` and `.decisions.jsonl`.

## Closed (2026-12-12)

Items 1 and 2 of the proposed direction are in the slam config, tested by
`test/test_slam_params.py`, and checked on the robot's runs. The early ending
has not been seen since.

Item 3, not ending a run on a stale map, is **F50** (low priority).

Never measured: the actual scan spacing, and the Pi's CPU before the change.
