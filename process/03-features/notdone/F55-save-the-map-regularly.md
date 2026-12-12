# F55 — Save the map regularly while it changes

**Priority**: Medium

**Date Created:** 2026-12-12

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: `slam_manager` saves the map about once a minute while the
map is changing. Whatever ends the session, at most about a minute of mapping
is lost. It absorbs I30.

## Why

- **The shutdown save does not work under a launch.** `slam_toolbox` is gone
  before `slam_manager` is told to stop. The robot's logs since 2026-12-04
  show *"slam_toolbox already stopped; no save at shutdown"* on at least 12
  maps (I30).
- **A teleop drive keeps almost nothing.** Today's other saves are at the
  first `/map`, at the end of an exploration session, and on request.
- **A crash or a power reset saves nothing at all.** The robot has a known
  brownout problem (dome_vision F69).

## The change

- **A timer in `slam_manager`**, about 60 s, as a parameter; 0 switches it off.
- **It saves only if the map's content changed** since the last save. `/map`
  is published every 10 s even when nothing changed (I33), so a new message is
  not evidence of a change.
- **It never starts a save while another is running.**
- **The other saves stay as they are,** including the shutdown save, which
  works when slam is still answering.

## Open questions (TF55.0)

- **Does a save stall slam or the Pi?** Recent maps are about 5 to 10 MB.
- **Is a save that is cut off safe?** If slam writes over the old files in
  place, a power loss during a save could destroy the good copy, and saving
  more often makes that more likely. If so, save under a temporary name and
  rename when complete.
**Settled:** the regular save also writes the `.pgm`/`.yaml`. I16 is fixed
first, so that `slam_manager` writes them itself.

## Out of scope

- The order in which a launch stops its nodes (better_launch's).
- Why the `.pgm`/`.yaml` export fails (I16).

## How to Demo

**Setup**: the robot, with `slam` started on a new `--map_name`.

**Steps**:
1. Drive by teleop for about three minutes, then stop the robot.
2. Wait a little over a minute, then stop the launch with Ctrl-C.
3. Start `slam` again with the same map name.

**Expected output**: `map_saved` events appear about once a minute during the
drive and stop once the map stops changing. The resumed map shows the whole
drive.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
