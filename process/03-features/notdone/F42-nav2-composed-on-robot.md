# F42 — Nav2 composed in one process on the robot

**Priority**: High

**Date Created:** 2026-11-30

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: Run the Nav2 servers as components in one container process,
not as 11 separate processes.

## Why

I19 measured a DDS discovery storm on the Pi: 127,000–263,000 loopback
packets/s, load average 40, exploration unusable. After a power cycle the
storm did not return, but bursts of 10,000–21,500 packets/s did, and they
lined up with Nav2 action-ACK timeouts and a planner running at 1 Hz.

The senders are the Nav2 servers. Each process has its own DDS participant,
and the stack runs about 22 of them. Composing Nav2 takes that to about 12.

**This is the leading candidate fix, not a proven one.** The feature includes
the measurement that decides whether it stays.

## Scope

- **`start_nav2`** (`dome_nav/launch_units.py`) starts one container,
  `nav2_container` (`rclcpp_components component_container_isolated`), and
  includes upstream `navigation_launch.py` with `use_composition:=True`.
- The container gets what upstream `bringup_launch.py` gives it: the Nav2
  params file, the `/tf` and `/tf_static` remaps, and the log level.
- **Same nodes, same names, same params file.** Nothing else about the `nav2`
  unit changes: still robot-only, still the explore config.
- **No switch back to separate processes.** The spec keeps only demonstrated
  configurations; if the measurement is worse, the change is reverted.

## Out of scope

- The sim launch files (`sim_nav2.launch.py`, `sim_nav_full.launch.py`).
- Composing `slam_toolbox` or the dome_nav Python nodes.
- `ROS_AUTOMATIC_DISCOVERY_RANGE` and other middleware settings (I19 lists
  them as separate candidates).
- The "Start occupied" wedge that ended the `f41demo3` run (I17 / F29).

## Risks

- **One crash stops all of Nav2,** where today it stops one server.
- **A lifecycle node may not reach `active`** in the container (compare the
  slam_toolbox problem in I36).
- The `isolated` container gives each component its own thread, so a busy
  controller should not starve the planner; this is checked live, not assumed.

## How to Demo

**Setup**: the robot on the floor, built with F42. A second SSH session for
the measurement.

**Steps**:
1. `bl dome2 robot.launch.py --options "d sl n e" --map_name f42demo1`
2. `ps -eo args | grep -c "[/]opt/ros/kilted/lib/nav2"` and
   `ros2 node list --no-daemon --spin-time 10`
3. `ros2 lifecycle get /controller_server` (and the other Nav2 servers)
4. Start the 5 s `sar` log from I19, then send the `ExploreArea` goal and let
   the run finish.
5. `python3 tools/explore_report.py` on the run's telemetry; read the Nav2
   logs for ACK timeouts and missed loop rates.

**Expected output**:
- One `component_container_isolated` process holds Nav2; no separate
  `controller_server`, `planner_server`, … processes.
- The node list has the same Nav2 node names as before, all `active`.
- Exploration runs and reaches goals.
- Loopback bursts and load average are lower than the `f41demo3` baseline in
  I19 (bursts to 21,500 packets/s, load peak 13.9), with no ACK timeouts in
  the BT navigator log. **If they are not lower, F42 is reverted and I19
  moves to its next candidate.**

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
