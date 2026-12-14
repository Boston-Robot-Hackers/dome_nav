---
version: "2.0"
generated: "2026-12-13"
---

# Appendix — the simulation, after the `sim_*.launch.py` files

This appendix used to explain a set of split simulation launch files:
`sim_robot`, `sim_slam`, `sim_nav2`, `sim_explore_node`, `sim_rviz` and the
composing `sim_nav_full`. **They no longer exist.** Commit `6171fa6` (2026-12-10,
"Sim through robot.launch.py units") deleted all six, together with
`config/dome3_sim.urdf` and `config/minimal_sim.urdf`. The simulation is now
started by dome2, and dome_nav keeps only what is specific to navigating in it.

The lessons from the old files did not all vanish, so this appendix says where
each one went.

## What dome_nav still holds for the sim

```mermaid
flowchart LR
    D2["dome2 vm_sim.launch.py<br/>Gazebo, robot, gate, watchdog"] -->|"unit=slam, sim=True, sim_time=True"| RL["dome_nav robot.launch.py"]
    D2 -->|"unit=nav2, sim=True"| RL
    D2 -->|"unit=explorer, sim=True"| RL
    RL --> LU["launch_units.start_unit"]
    LU --> CFG["sim parameter files:<br/>mapper_params_online_async_sim.yaml<br/>nav2_params_explore_sim.yaml<br/>explorer_sim.yaml"]
    W["worlds/*.world<br/>house, multi_room,<br/>narrow_door, simple_room"] --> D2
```

- **A `sim` flag on `UnitArgs`.** It makes the `slam`, `nav2` and `explorer`
  units pick the sim's parameter files (chapter 11). It is separate from
  `sim_time`, which is only the clock, so a bag replay can use sim time with the
  real parameters.
- **Three sim parameter files** in `config/`: `mapper_params_online_async_sim.yaml`,
  `nav2_params_explore_sim.yaml` and `explorer_sim.yaml`. The last one says in its
  header that its values are the defaults `sim_explore_node.launch.py` used to
  pass by hand, "now that it is retired". `--explore_params <file>` on
  `robot.launch.py` swaps it for another file, to compare tunings.
- **The worlds.** `worlds/` holds `house.world`, `multi_room.world`,
  `narrow_door.world` and `simple_room.world`.
- **Spawn points per world** in `utils.py` (`WORLD_SPAWN_XY`; chapter 1), which
  dome2's `vm_sim.launch.py` imports together with `write_config`.

## Where the old lessons went

- **The anonymous-node trap.** `robot_state_publisher` must be given an explicit
  `name=`, or better_launch scans every process for a unique name. dome2's
  `vm_sim.launch.py` keeps the explicit name and a comment saying why.
- **The URDF goes in a params file.** A 300-line URDF as one command-line
  argument hangs the process spawn, so it is written with `write_config`
  (content-addressed, chapter 1) and passed by path. `vm_sim.launch.py` does the
  same.
- **Ordering is not readiness.** The old `sim_nav_full` waited for `map->odom`
  before starting Nav2 (`wait_for_map_odom_tf`). `vm_sim.launch.py` includes the
  `slam` unit and then the `nav2` unit (its lines 184 to 186) and has no such wait
  of its own. Whether the units' start-up handles it is not shown there.
- **Literal defaults only.** better_launch reads a launch file's arguments by
  parsing its function signature without importing it, so a default must be a
  literal. This is why `robot.launch.py` and `remote.launch.py` stay as two
  files with their own signatures (chapter 11), and why the old sim files
  carried duplicated defaults. Removing them removed that duplicate.
- **The short process title.** The old `sim_nav_full` shortened its process
  title, because ROS names log files after it and eight arguments made a name
  over the 255-character limit. dome_nav's remaining launch files do not do
  this.

For the sim's own design (isolation on ROS domain 42, the velocity gate, the
command watchdog, headless Gazebo) read dome2's chapter 6.

## Observations and possible improvements

- **The sim parameter files are copies in spirit.** `explorer_sim.yaml` repeats
  most of `EXPLORER_PARAMS` with different numbers (for example
  `min_frontier_size` 5 against 10, `use_path_distance` off against on). Nothing
  checks that a change to the robot's tuning is considered for the sim's.
- **The sim does not run the tuning the robot runs.** `use_path_distance` is
  off in the sim and on for the robot, so a sim run does not exercise the
  robot's path-distance picking.
- **No readiness gate for `map->odom` is visible in `vm_sim`.** If Nav2's
  costmap needs the frame before it activates, the ordering has to come from the
  units; a short test or comment would record which.
