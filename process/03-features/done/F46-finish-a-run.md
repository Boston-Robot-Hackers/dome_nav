# F46 — Finish a run: stop the start-occupied wedge (scorer stage R)

**Priority**: High

**Date Created:** 2026-12-02

**Done:** yes

**Tasks File Created:** yes

**Tests Written:** yes

**Test Passing:** yes

**Description**: Stage R of `process/02-doc/design-pass1-scorer.md`. No
robot run has ended because the area was explored. Run `f45run1` showed two
separate causes (`process/04-tasks/results/TF45-results.md`, TF45.8). This
feature fixes the first and diagnoses the second.

## Cause 1: the planner refuses to start from where the robot stands

- The global costmap is the SLAM map plus inflation, nothing else.
- The map drew a 2 × 8 cm leg as 15 × 10 cm and about 13 cm from where the
  lidar saw it. That put an obstacle 0.09 m from the robot's centre, inside
  the 0.17 m `robot_radius`.
- The robot had touched nothing. The planner answered *"Start occupied"*
  three times and the session ended.
- Runs `f41demo3` and `f41full2` ended the same way.

### The fix proposed

**Turn on `footprint_clearing_enabled` in the global costmap's static
layer** (explore parameter files). The layer then treats the cells under the
robot's footprint as free: the robot is standing there, so they are.

- It is a Nav2 option, present in the installed Kilted static layer.
  `restore_cleared_footprint` stays on (its default), so the map's cells
  come back.
- It does not depend on why the map is wrong: a fat leg, a pose error and a
  phantom obstacle (I17) all end in the same refusal.

**Revised 2026-12-02 after TF46.0 (owner chose option 1):** Nav2 moves the
cleared patch only when a new `/map` arrives, every 10 s, and the explorer
retried within a second. So the setting alone is not enough, and the
explorer changes too:

- **After a start-occupied abort the explorer sends no goal until a new map
  has arrived** and the costmap has had 3 s to take it in. It gives up
  waiting after 15 s and retries anyway.
- A `start_occupied_wait` event marks each wait.
- The wedge stop is unchanged: three start-occupied aborts from the same
  pose end the session. Each of the three now follows a fresh map, so the
  stop means the clearing did not help, and it takes up to about 30 s
  longer to reach.

### What it does not do

- It does not make the map right. A path may still be planned close to a
  misplaced leg; the controller and the local costmap, which use the live
  lidar, keep the robot off the real one.
- It does not move a robot that is really touching something. That is F29
  (deferred), and is not revived here.

## Cause 2: the controller commands zero near an obstacle (I21)

- In goal 3 of `f45run1` the command was near zero for 22 s. It was already
  zero at `/cmd_vel_smoothed`, before the collision monitor, so the monitor
  did not cause it.
- The robot's own cell was free in both costmaps; inscribed cost began two
  to three cells away.
- **Cause not established.** This feature records what is needed to find
  it and writes down the finding. **The fix is not in this feature.**

## Out of scope

- R2 (a blocked ending while usable frontiers remain, I20): not seen since
  F45 began recording; nothing to build against yet.
- R3, obstacles below the lidar: F37.
- Goal cells that are unknown in the global costmap (seen in `f45run1`):
  noted for later.
- Any scorer change: stage B.

## How to Demo

**Setup**: the robot stack, `bl dome2 robot.launch.py --options "d sl n e"
--map_name f46run1`, in the same rooms as `f45run1`, with the thin-legged
furniture in place.

**Steps**:
1. Send an `ExploreArea` goal and let the session end. Do not help the
   robot.
2. `grep -c "Start occupied" <the launch log>`
3. `python3 tools/explore_report.py ~/.dome/telemetry/explore-<date>-f46run1.jsonl`
4. Repeat once (`f46run2`).

**Expected output**:
1. Each run ends by itself.
2. `0`, or every *"Start occupied"* recovered from without help (the
   fresh-map wait of TF46.1a). Reworded 2026-12-04; it first said `0` in
   both runs, and `thu11` had 21 lines from one recovered episode.
3. No session ends `wedged` from aborted goals. Each run ends
   `EXPLORED_DONE`, or blocked with every remaining frontier explained by
   the `rejected` lists and snapshots. **That is stage R's gate.**

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
