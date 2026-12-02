# F44 — Save the map at session end and on shutdown

**Priority**: High

**Date Created:** 2026-12-02

**Done:** yes

**Tasks File Created:** yes

**Tests Written:** yes

**Test Passing:** yes (425 passed; live checks on an isolated ROS domain)

**Description**: No exploration run's map survived: only the save made at
the first `/map`, seconds after launch, reached disk (I18). This feature
makes the shutdown save work and adds a save at the end of every exploration
session, which settles spec open decision 5.

Approved by the owner on 2026-12-02 as the fix for I18; filed as a feature
because the session-end save is a behaviour change.

## What changes

- **Shutdown save fixed.** `slam_manager_node`'s `main()` handles SIGINT and
  SIGTERM itself and keeps the context alive until `on_shutdown` has saved.
- **New service `/dome_nav/save_map`** (`std_srvs/Trigger`) on
  `slam_manager_node`. It starts a save; the `map_saved` or
  `map_save_failed` event reports the result.
- **The explorer calls it at every session end,** whatever the outcome. If
  the service is absent it logs a warning and carries on.

## Cause of I18

rclpy's signal handler shuts the context down as soon as the signal
arrives. That finalizes the lifecycle node at once, so `main()`'s own
`trigger_shutdown()` was refused (*"Unable to start transition 7 from
current state (12, 'shuttingdown')"*) and `on_shutdown`, which holds the
save, never ran. `better_launch` attaches no lifecycle manager to this node
(`lifecycle_waittime=None`), so it was not involved.

## Limits

- **The shutdown save is best-effort.** When a launch stops, `slam_toolbox`
  is being stopped too; the save needs it to still answer.
- **Not yet run on the robot with the real `slam_toolbox`.**
- **I29 makes the explorer end a session three times,** so three saves are
  requested within two seconds until I29 is fixed.

## How to Demo

**Setup**: the robot stack, `bl dome2 robot.launch.py --options "d sl n e"
--map_name f44demo`.

**Steps**:
1. Note the time of `~/.dome/slam_maps/f44demo.posegraph`.
2. Send an `ExploreArea` goal and let the session end.
3. Look at the file time again, and at `/dome_nav/events`.
4. `ros2 service call /dome_nav/save_map std_srvs/srv/Trigger`
5. Stop the launch and look at the file time once more.

**Expected output**: the file time moves at steps 3, 4 and 5; a `map_saved`
event follows each; no *"Unable to start transition"* error at step 5.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
