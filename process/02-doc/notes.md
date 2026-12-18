# dome_nav — Project Notes

## Architecture decisions

- slam_toolbox `online_async` mode chosen over `localization` — allows map to grow
  as robot explores new rooms. Switch to `localization` only once map is stable.
- `map_start_at_dock: true` — robot must always boot at same physical origin.
  If this assumption breaks, switch to a manual initial pose estimate via RViz or
  a `/initialpose` publisher.
- AMCL disabled — slam_toolbox owns the `map → odom` transform. AMCL and
  slam_toolbox cannot coexist as both publish the same TF edge.
- Nav2 goal frame is `map` — requires slam_toolbox to be running before any
  goal is sent (explorer here, or dome_mission's `NavigateToPose`). Startup
  order: slam first, nav second.
- The semantic map is recorded in `map` frame by the sibling `dome_semantic`
  package (F33). dome_nav never depends on `dome_semantic_msgs`.

## Architecture essentials

- **One explorer node for sim and real:** `explorer_manager_node.py`
  (injected `ExploreAlgorithm`, default `FrontierAlgorithm`). Sim vs real
  differ only by ROS params. Exposes the `ExploreArea` action (`dome_nav_msgs`);
  no `/intent` — that's dome_mission's.
- **F23 decoupling:** node knows nothing about frontiers. Protocol =
  `next_goal(ctx) -> GoalDecision` (`NEW_GOAL/NO_TARGETS_BLOCKED/EXPLORED_DONE`);
  viz/diag/telemetry are optional hooks via `getattr`. The algorithm side is
  ROS-free (F39): it names a `tuning_cls`, and the node declares those params.
- **No YAML patching.** `config/` holds standalone commented copies of upstream
  defaults; launch files load them verbatim. Derived configs mark deltas with
  `# UPSTREAM <val>: why`.
- **slam** runs via upstream `online_async_launch.py`; maps persisted by
  `slam_manager_node` (`--map_name`). Re-running an existing name **resumes** it.
- **Gotcha — copy-install:** `colcon build --packages-select dome_nav` after
  every source edit.
- **Gotcha — orphan processes:** stale nodes/`gz sim` cause TF/clock collisions;
  `ps` audit + `kill -9` beats `pkill -f`.

## Key params

- **Where each kind of parameter lives** (the long inventory,
  `tunable_parameters.md`, was deleted 2026-12-18; it is in git):
  - **Frontier tuning:** the dataclass in `dome_nav/frontier_params.py`
    (names and defaults).
  - **What the robot runs:** `EXPLORER_PARAMS` in `dome_nav/launch_units.py`.
    The sim uses `config/explorer_sim.yaml`.
  - **Nav2:** `config/nav2_params_explore_real.yaml` (sim:
    `nav2_params_explore_sim.yaml`). Each difference from upstream is judged
    in `nav2-params-vs-upstream.md`.
  - **slam:** `config/mapper_params_online_async.yaml` (sim: `..._sim.yaml`).
  - **Not parameters:** the node constants below; changing one is a code edit.
- **What the robot actually runs** for frontier params: *Exploration facts*
  below (`EXPLORER_PARAMS` in `dome_nav/launch_units.py`). The dataclass
  defaults differ.
- **Node constants** (`dome_nav/explorer_manager_node.py`): `EXPLORE_HZ` 1,
  `NO_TARGET_PATIENCE` 14, `STUCK_T_S` 20, `MAX_GOAL_ATTEMPTS` 8. The goal
  timeout is `GOAL_TIMEOUT_BASE_S` 30 plus distance /
  `GOAL_TIMEOUT_SPEED_MPS` 0.1.

**Known tuning notes:**

- **Planner:** the real configs use SmacPlanner2D and sim uses NavFn.
- **MPPI CPU on the real robot is high.** Untried: `batch_size` 1000 → 500
  and 20 → 10 Hz.


## Launch

```bash
# Real robot — modes are dome2 launch files that include dome_nav units (F36).
# dome2's base.launch.py (drivers, battery) must already be running.
bl dome_nav robot.launch.py --map_name <name>                    # slam: teleop mapping
bl dome2 explore.launch.py --map_name <name>                     # explore, all on robot
# explore with the explorer on the remote host (VM):
bl dome2 explore.launch.py --map_name <name> --explorer False    # robot
bl dome2 station.launch.py --explorer True --map_name <name>     # VM
bl dome_nav robot_nav.launch.py                                  # nav: AMCL; broken until F36 TF36.3

# One unit on its own:
bl dome_nav robot.launch.py --unit nav2
bl dome_nav robot.launch.py --unit nav2 --goals person     # goals set in rviz2: 0.25 m, 0.25 rad
bl dome_nav robot.launch.py --unit slam_localize --map_name <name>  # find the robot on a saved map; set the pose in rviz2 (it assumes the map's 0, 0: odometry's zero, not where mapping began)
bl dome_nav robot.launch.py --unit nav2 --log_level info   # full Nav2 output (default warn, F38)
bl dome_nav robot.launch.py --unit announcer               # speak /dome_nav/events (needs dome_voice speech_output)
bl dome_nav robot.launch.py --unit depth_cloud             # /dome_nav/depth_points and depth_marks from dome_vision's /oak/depth_small (F37)
bl dome_nav robot.launch.py --unit floor_clutter           # /dome_nav/clutter_marks and clutter_clear from dome_vision's colour image (F54)

# Sim: dome2's vm_sim.launch.py (dome2 F06; dome_nav's sim_* files were
# deleted 2026-12-10). It includes the units above with --sim True, which
# picks the *_sim params and config/explorer_sim.yaml. On the VM:
ROS_DOMAIN_ID=42 bl dome2 vm_sim.launch.py --map_name <name> --world_name multi_room
# Worlds: simple_room, multi_room, narrow_door (multi_room plus a closet
# behind a 0.25 m gap the robot cannot enter), house (15 x 15 m, seven rooms,
# two loops, furniture whose legs the lidar sees; layout in its header).
# Another tuning: a params file in config/, --explore_params <file>.
```

`robot.launch.py` offers every unit (its docstring lists them);
`remote.launch.py` offers `slam` and `explorer`. `nav2` is robot-only while
it includes the safety stop. `robot_nav.launch.py` loads `nav2_params_real.yaml` and
`nav2_params_localization_real.yaml`, neither migrated to Kilted; F36 TF36.3 replaces them.
The `nav2` unit uses `nav2_params_explore_real.yaml`, which already carries
the Kilted fix. `robot_explore.launch.py` was deleted on 2026-12-17.

**Nav2 is one process (F42).** The `nav2` unit runs every Nav2 server as a
component in `nav2_container`:

- `ros2 component list` shows the servers; `ps` shows one
  `component_container_isolated`, not `controller_server`, `planner_server`, …
- Node names, topics and `ros2 lifecycle get /<server>` are unchanged.
- All Nav2 output comes from that one process and its one log file.
- A crash in any server takes down all of Nav2.
- **The upstream launch files of `slam` and `nav2` run as `ros2 launch`
  processes,** not through `bl.include`, whose fork can freeze (I31).
- **Those two units don't use Fast DDS shared memory** (I36). Other nodes
  still reach them over UDP on the same computer.
- **Every new ROS program hangs, even `ros2 node list`?** A shared-memory lock
  is stuck, probably since a crash (I37). With the robot still: `dm base-stop`,
  `pkill -9 -f ros2-daemon`,
  `rm -f /dev/shm/fastdds_* /dev/shm/sem.fastdds_*`, `dm base-restart`.

`nav_experiment`, `nav2_experiment_navigation` and `just_explorer` were deleted
on 2026-11-19 (dome2 F05, TF05.3). Git history keeps them.

**`bl` needs a terminal.** Started from a script or an assistant's shell it
exits at once ("cannot schedule new futures after interpreter shutdown").
Give it one with `script`:

```bash
script -qfc "bl dome_nav robot.launch.py --unit depth_cloud" /tmp/bl.log
```

## Cross-machine and dome2 commands

- **Cross-machine CLI checks** need the daemon off and a longer spin:
  `ros2 node list --no-daemon --spin-time 10`.
- **dome2's tests** run with the system Python: `/usr/bin/python3 -m pytest`.

- **Mac test runs** need `--continue-on-collection-errors`. `uv` and `ruff`
  are on the Mac's PATH; `uv` is not installed on the robot.


## Exploration control

Exploration is the `ExploreArea` action (`dome_nav_msgs`) served at
`/explore_area`. dome_mission calls it in normal use; from the CLI:

```bash
# Needed after every launch, sim included: the explorer idles until it gets a goal.
ros2 action send_goal --feedback /explore_area dome_nav_msgs/action/ExploreArea "{map_name: ''}"
# Ctrl-C cancels the goal = "explore stop" (outcome STOPPED)
ros2 topic echo /explore/status
tail -f ~/.dome/telemetry/explore-*.jsonl   # see Telemetry convention (F38)
ros2 topic echo /dome_nav/events           # same rows, live
```

**Why a run ended (F45):** the `rejected` list on `goal_sent` and
`no_frontier` rows shows candidates the node dropped for the costmap; the
snapshots file beside the telemetry file holds the map and global costmap at
each failed goal. `costmap_snapshots` (`failures`, `all`, `off`) sets how
often; it is read once at startup, so set it as a launch parameter, not
with `ros2 param set`.

Empty `map_name` means the running session's map. Result `outcome`:
`EXPLORED_DONE`, `STOPPED`, `NO_TARGETS_BLOCKED`. `/explore/markers`:
frontiers yellow, blacklist red, goal cyan.

**`ros2 param set` does not change the explorer.** It reads every
parameter once at startup (`explore_context.py`, `tuning_field`); the
*dynamic* marker is documentation only. `ros2 param get` returns the new
value all the same. Set explorer parameters at launch (run `thu10`,
2026-12-03).

**Check what a run really ran with.** The first row of its explore
telemetry (`session_start`, `params`) records the explorer's parameters. An
edit to `EXPLORER_PARAMS` only counts on the machine that runs the explorer;
run `base2` was spoiled by an edit made on the robot while the explorer ran
on the VM (2026-12-08).

**Don't run `ros2` CLI checks while the robot explores.** Ten in a row pushed
the load to 10 and tripped a collision-monitor stop (2026-12-01).

**Exploration-failure bag.** With the explore stack up, record into
`~/.dome/bags/<name>` (or use dome2's `dm bag`):

```bash
ros2 bag record -s mcap -o ~/.dome/bags/<name> /tf /tf_static /odom /scan /map /plan /local_costmap/costmap /global_costmap/costmap /cmd_vel_nav /cmd_vel_smoothed /cmd_vel /collision_monitor_state /navigate_to_pose/_action/status /explore/markers /explore/status /dome_nav/events
```

The three velocity topics are the chain controller → smoother → collision
monitor, so comparing them shows which stage zeroed a command (F46). The
bag did not raise the Pi's load in run `f45run1`.



## Tests that need a live stack

`test/test_map_validation.py` is marked `manual`: its four tests fail unless
the slam stack is running. A plain run leaves them out (`addopts` in
`setup.cfg`, since 2026-12-08). To run them, with the stack up:

```bash
python3 -m pytest test/ -m manual
```

## Saved maps as images

A saved map's `.pgm` (`~/.dome/slam_maps/<name>.pgm`, `mode: trinary`) holds
254 for free, 0 for occupied and 205 for unknown, with row 0 at the *top*.
Flip it vertically to get the grid's row order (`rooms_cut.py`, `load`).

## Sim troubleshooting

Rescued from the deleted `simhowto.md` (2026-11-28). Not re-run since.

- **Gazebo flickers or is blank on the VM:** `export LIBGL_ALWAYS_SOFTWARE=1`
  in every terminal.
- **`OdomSmoother has not received any data yet`:** `/odom` is not publishing,
  or `bt_navigator` started before Gazebo. Check `ros2 topic hz /odom`.
- **`NavigateToPose server not ready`:** Nav2 is still activating, or
  `bt_navigator` crashed. Check `ros2 lifecycle get /bt_navigator`.
- **No explore markers in RViz:** Fixed Frame must be `map`; add a MarkerArray
  display on `/explore/markers`.
- **Readiness checks:** `ros2 topic hz /scan /odom /clock`, then `/map` and
  `ros2 run tf2_ros tf2_echo map odom`, then
  `ros2 action info /navigate_to_pose`.
- **Gate events:** `ros2 topic echo /collision_monitor_state`.
- **RViz on the VM (seen 2026-11-30):** slow to open, and the Map display logs
  a GLSL shader link error (`indexed_8bit_image`) under software rendering.
  Markers still draw. Start RViz before the sim stack if it hangs.
- **`ros2 node list` hangs:** `ros2 daemon stop`, then
  `ros2 node list --no-daemon --spin-time 10`. A VM reboot cleared it once.
- **Launch aborts with "File name too long":** ROS names its log file after
  the process title, which `better_launch` fills with every launch argument.
  The old `sim_nav_full.launch.py` (deleted 2026-12-10) set a short title
  for this reason; a launch file with a long argument list needs the same.

## Telemetry convention (F38, all DOME packages)

Every telemetry writer under `~/.dome/telemetry/` follows one shape:

- **File name:** `<source>-<YYYY-MM-DD>[-<map>][-N].jsonl`, e.g.
  `explore-2026-11-24-n2402.jsonl`. `-N` (2, 3, ...) only on collision.
- **Format:** JSON lines, one object per line.
- **Required fields:** `source` (writer, e.g. `explore`, `slam`, `battery`),
  `event`, `stamp` (ISO-8601 local wall time), `ts` (monotonic seconds).
  Event-specific fields follow.

dome_nav's writer migrated in F38. `dome_control` (`telemetryDDMMYY.csv`) and
`dome_telemetry` (`MM-DD-telemetry`) have chores in their own repos.

## Battery (read 2026-12-01)

- **Monitor:** an INA219 at address `0x41` on I2C bus 1. The user is in the
  `i2c` group and Python's `smbus` is installed, so it can be read directly.
- **Read-only method:** read the bus-voltage and shunt-voltage registers.
  Positive shunt voltage means charging (convention in
  `dome_telemetry/ups_status.py`).
- **The chip's own current and power registers need calibration.** The
  telemetry node writes it at startup; when the node isn't running the
  calibration register reads 0. Derive current from the shunt voltage with
  the 0.01 Ω shunt the driver assumes (not measured).
- **The driver's percentage reads 100% on charge:** the voltage sits above
  its "full" figure, so it means "charging and near full".

## Collision monitor: the lock, and the robot's shape

- **The body is an octagon that fits a 0.32 m circle** (owner,
  2026-12-03): corners 0.16 m from the centre, flat sides about 0.148 m.
  Taken as regular and centred between the wheels; not measured.
- **The monitor's `approach` action locks.** With `min_points` or more
  scan points inside its polygon at the present pose, it zeroes every
  command whatever its direction (`polygon.cpp`, `getCollisionTime`,
  Nav2 `kilted`). The action itself slows the robot to rest at the
  polygon's edge, so it leads into the lock. Run `thu10` ended this way.
- **So the monitor's footprint must be inside the body:** a 0.14 m
  `circle` in `nav2_params_explore_real.yaml` (TF46.16). The costmaps
  keep 0.17 m. The other parameter files still use the costmap's
  footprint.

- **Testing the monitor by hand:** publish on its input, not on
  `/cmd_vel`, which goes around it. With the stack up and no goal:
  `ros2 topic pub -r 10 /cmd_vel_smoothed geometry_msgs/msg/Twist "{linear: {x: -0.05}}"`.
  Passed at 2 cm from a wall (2026-12-04).
- **Path distance is on for the real robot** (`EXPLORER_PARAMS`,
  2026-12-04). In `dropped`, `no_path` mostly counts frontier cells
  within the robot's radius of a wall, not rooms cut off (`fri01`: 205
  of 222).

## Collision monitor probe commands (F29 investigation, deferred)

```bash
ros2 topic echo /collision_monitor_state                      # action change; 3=APPROACH, 1=STOP
ros2 topic echo /collision_monitor/collision_points_marker    # base-frame points (lazy)
# throttle = out/in cmd_vel linear.x ratio
ros2 param set /collision_monitor FootprintApproach.enabled false   # dynamic escape toggle
```

## Map persistence details

slam_toolbox serializes two files: `.posegraph` (pose graph nodes and edges) and
`.data` (raw scan data). Both required to resume. Occupancy grid PNG is separate
and only needed for Nav2 static layer on localization-only runs.

**When the map is saved (F44):** at the first `/map`, at every exploration
session end, and at shutdown. To save by hand, for example while mapping by
teleop:

```bash
ros2 service call /dome_nav/save_map std_srvs/srv/Trigger
```

**`slam_manager_node` handles SIGINT and SIGTERM itself.** rclpy's own
handlers shut the context down first, which finalizes a lifecycle node
before `on_shutdown` runs, so nothing in `on_shutdown` can call a service.
Any other lifecycle node that must do ROS work while stopping needs the same
(`rclpy.init(signal_handler_options=SignalHandlerOptions.NO)`).

### Resume — re-running a map name continues it

`slam_manager_node` both loads and saves, keyed by `map_persist_path`
(`~/.dome/slam_maps/<map_name>`):

- **Load:** on activate, if `<path>.posegraph` exists it calls
  `/slam_toolbox/deserialize_map` with `START_AT_FIRST_NODE`, so the run
  continues that map. Missing file → fresh map.
- **Save:** `/slam_toolbox/serialize_map` once on the first `/map`, and
  synchronously on clean shutdown (I01). Then exports `<path>.pgm/.yaml` via
  `/slam_toolbox/save_map` when `export_legacy_map` is true (default).

The mapper config therefore **omits `map_file_name`** — slam_manager owns map
identity, not slam_toolbox. Corrected 2026-11-23: this section previously said
the node never loads, which the code contradicts.

`map_file_name` (if ever used instead) points at the posegraph base name, NO
extension — not the PNG/YAML. Gotcha: `map_start_at_dock: true` forces the
origin, and resume matches the graph's first node, so the robot must actually
start at the dock or the resumed map begins misaligned.

## Navigation investigation findings (migrated from deleted experiments.md)

`experiments.md` + `experiments/` were removed 2026-07-17; full run logs, conclusion
tables, and costmap probes are in git history (`git show 3d1b187:experiments.md`).
The durable findings:

### Bug 1 — velocity_smoother deadband froze the robot (SOLVED)
`velocity_smoother.deadband_velocity: [0.1, 0.0, 0.3]` ZEROS any command below the
threshold (it does not round up). MPPI emits normal small angular commands (~0.16
rad/s) during path following; the 0.3 turn deadband zeroed them, so the base got 0
and never moved. **Fix: `deadband_velocity: [0.0, 0.0, 0.0]`** (upstream's default) in
both real configs. The "robot can't turn below 0.5 rad/s hardware stiction" theory was
false — pure upstream moved fine.

### Bug 2 — start-in-inflation deadlock (UNSOLVED; inherent Nav2)
When the robot STARTS inside a local_costmap inflation zone it won't move. Not one
gate but **three independent ones, all firing**:
1. **Planner start-occupied** — start cell cost ≥ 253 (inscribed) → planner rejects
   the start, no path ever produced (`Failed to create plan with tolerance 0.5`).
2. **backup self-abort** — behavior_server's OWN internal DriveOnHeading collision
   check (`Collision Ahead - Exiting DriveOnHeading`), separate from collision_monitor.
3. **spin** — collision_monitor FootprintApproach scales cmd_vel to ~0.

Key facts:
- The 253 inscribed ring is set by **`robot_radius`** (0.15, inscribed ~0.164 m), NOT
  `inflation_radius` — lowering inflation does nothing to it. Escape only when the
  robot center is > 0.15 m from the obstacle. Can't shrink below true robot size.
- collision_monitor is the downstream master gate, but disabling it frees ONLY gate 3;
  gates 1 and 2 still fire. (E5 experiment, never run on hardware.)
- Global costmap (planner) = static_layer only → mapped walls. Local costmap
  (backup/spin/MPPI) = voxel_layer only → live lidar. No stock recovery follows the
  cost gradient out, so the free direction is never used.
- **Fixes (no code):** don't start in inflation (place ≥0.2 m off walls); manual teleop
  nudge out of the 253 ring, then resume. **Code fix would be** a custom escape recovery
  that blind-backs a short distance bypassing both collision checks.
- `time_before_collision` 1.2→0.5 (E6/E7) and collision_monitor-off (E5) are DESIGNED
  but **never run** — hypotheses, not results. F25 mini config carries the 0.5 tweak
  flagged UNVERIFIED.

### Pi CPU campaign (idle CPU reduction, CONFIRMED on hardware)
Every node burned CPU even with no goal. Independent causes, each fixed; net idle load
avg 5.46 → ~2, idle 68% → 84%.
- **C1** — `explorer_manager_node` held standing subs to `/map` + both costmaps; rclpy
  deserializes the FULL OccupancyGrid on every publish (10–20% idle). Fix: lazy
  on-demand `fetch_grid` via `wait_for_message` with latched QoS, only when about to
  pick a frontier. → 8.9%.
- **C2** — `nav2_bringup navigation_launch.py` boots route_server + waypoint_follower +
  docking_server ACTIVE (~7% each, bond heartbeat + DDS) even though dome_nav calls
  none. Fix: `nav2_experiment_navigation.launch.py` dropped them from `lifecycle_nodes`
  (that file was deleted on 2026-11-19, dome2 F05; keep the fix in mind for any trimmed Nav2).
  → load 5.46→1.07. **The `nav2` unit still runs upstream nav2_bringup
  (untrimmed by choice).**
- **C3** — nav-on-NOGO CPU spike (load 12) is Bug 2's deadlock busy-looping (planner
  retries at 20 Hz + recovery loop), NOT a separate bug.
- **C4** — `explorer_manager_node` TF listener deserializes `/tf` (~40 Hz, Python) ~8%
  idle. Fix: lazy TransformListener created on `exploration_start`, torn down on stop.
  Idle node holds no listener → <2%.

Rule of thumb from C1/C2/C4: an ACTIVE ROS node's standing subscription always pays
full deserialization; no QoS throttles by time. Cut it only by not subscribing
(lazy/on-demand `wait_for_message`) or dropping the node from the launch.

## Harmless log noise

- **`planner_server`: "Inflation layer either not found or inflation is not
  set sufficiently for optimized non-circular collision checking..."** — a
  false alarm with `SmacPlanner2D` on Kilted (Nav2 1.4.2). `SmacPlanner2D::configure`
  passes a hard-coded collision cost of `0.0` to
  `GridCollisionChecker::setFootprint`, which logs this whenever the cost is
  `<= 0`, before it checks the circular-footprint flag. The value is never
  used for a circular robot. It fires on every configure regardless of the
  costmap; our global inflation (0.2 m > `robot_radius` 0.17 m) is fine.
  Verified against the `kilted` branch source, 2026-11-23.

## Hazard: obstacles below the lidar plane are invisible

The 2D lidar sees one slice about 0.175 m above the floor (0.105 m above
`base_link`; see *Exploration facts*). Anything lower (a book, a low step,
a toy) is missing from `/map` and both costmaps, so Nav2 plans straight into
it and the robot wedges. Live 2026-11-23 (`n2302`): wedged at `(-5.6, 3.7)`;
the explorer's wedge stop (I14) ended the session as `NO_TARGETS_BLOCKED`.
**Since F37 (closed 2026-12-15)** the local costmap marks things 4 to 30 cm
high within 1.5 m from the depth camera, when dome_vision runs. Flatter
things (a cable, a sock) are still unseen: F54, deferred. `/map` and the
global costmap still show none of it.

## Exploration facts (code read 2026-11-27; corrected 2026-12-18)

From a review of the explorer against the code. *Confirmed* means the cited
file was re-read; *reported* means one reviewer agent checked it. Nothing was
measured on the robot. On 2026-12-18 the parameters, the map freshness and
the goal timeout were read again and corrected; the *reported* lines were
not rechecked.

**Parameters the robot actually runs** (`EXPLORER_PARAMS` in
`dome_nav/launch_units.py`, confirmed):

- `min_frontier_dist` 0.5 m, `min_goal_dist_m` 0.6, `preferred_goal_distance`
  2.0 m, `min_frontier_size` 10, `frontier_buffer_cells` 0, `w_distance` 1.0,
  `w_novelty` 1.0, `w_clearance` 1.0, `robot_radius` 0.17,
  `clearance_margin_m` 0.20, `use_path_distance` on, `look_pass` off,
  `near_frontier_m` 0.5, `max_frontier_dist` 0 (off).
- The dataclass defaults in `dome_nav/frontier_params.py` differ (1.3 m, 1.0 m,
  15 cells). Don't quote those as the robot's values.

**Sensor heights** (`dome2/config/dome3.urdf`, `dome2/config/dome3_sim.urdf`;
confirmed in the URDF, not measured):

- `base_link` is 0.07 m above the footprint. The lidar is about 0.175 m above
  the floor and the camera about 0.145 m.
- The camera is below the lidar plane, so it cannot see over anything that
  blocks the lidar.
- Lidar range is 10 m (confirmed).

**Map freshness** (confirmed):

- `map_update_interval` is 10 s. A scan is added about every 0.27 m of
  travel (`minimum_travel_distance` 0.3, `minimum_travel_heading` 0.0, since
  2026-12-04); a turn on the spot adds none.
- `xy_goal_tolerance` is 0.5 m, so a "reached" goal can be about 0.8 m from
  its frontier. `min_goal_dist_m` 0.6 keeps goals from being "reached"
  without a move, but a move of 0.1 m may still add no scan (F50).
- Any rule that judges a frontier after arrival needs a `/map` stamped after
  arrival.

**Failure handling:**

- The goal timeout is a ceiling, 30 s plus the path length at 0.1 m/s
  (F41), and runs only while a goal is active. No progress for 20 s
  (`STUCK_T_S`) is what usually ends a hopeless goal; I48 is about that
  being shorter than Nav2's own recovery.
- Only no-progress and "start occupied" failures count toward the stuck stop;
  timeouts and aborts do not (reported).
- Goals are always sent at yaw 0 (reported).
- The node rejects candidates after the algorithm picks them and returns them
  only as extra blacklist points (reported).
- The global costmap has no obstacle layer (confirmed), and needs none for
  phantoms: cells under the robot count as free (F46; I17 closed).

**Measured 2026-12-07 (TF47.7 sim runs, I33 check):**

- **Every goal stops about 0.49 m short.** Nav2 reports "reached" at the edge
  of `xy_goal_tolerance` (0.5 m in the sim and real explore configs); all 15
  goals in `tf477on2` and `tf477off2` stopped 0.48 to 0.53 m short.
- **A gap under 0.34 m is impassable to the explorer; wider is not.** The
  path field needs `robot_radius` (0.17 m) of clearance, and only with
  `use_path_distance` on. The 0.74 m figure in `launch_units.py` is for a
  goal *inside* a passage.
- **`/map` is published every 10 s** (`map_update_interval`), so goal
  decisions under 10 s apart see the same map.
- **Where the records are:** explore telemetry is on the machine that runs
  the explorer (lately the VM); slam telemetry and the per-node `ros` logs
  (`~/.ros/log/ekf_node_*.log`, `async_slam_toolbox_node_*.log`) are on the
  robot. Claude sessions on the robot cannot reach the VM; copy files over
  with `scp` to the robot's `/tmp`.

## OAK-D depth stream (TF37.0, measured 2026-12-10)

Measured on the robot with dome_vision alone (`roboflow_oak.yaml`, depth on);
the code facts are from `dome_vision/pipeline.py` and `dome_vision_ros/node.py`.
Raw numbers: `process/04-tasks/results/TF37-results.md`.

- **`/oak/depth` is 640x360 since dome_vision F73** (it was 1920x1080, 4.1 MB
  a message, when measured), `16UC1` in millimetres, 10 Hz, frame
  `camera_link`, QoS best-effort. Published only while something subscribes.
- **Depth is aligned to the RGB camera** (`setDepthAlign(CAM_A)`), at the
  full 1080p frame, not the 512x512 preview.
- **`/oak/camera_info` describes the 512x512 preview, not the depth image.**
  Use `/oak/depth_small/camera_info` with `/oak/depth_small` (dome_vision
  F73): 160x90 since the factor became 4 on 2026-12-10 (`fx` 114.4); 320x180
  before, whose 0.9 MB cloud Nav2's costmap did not take (TF37.2). Until
  2026-12-10 `/oak/camera_info` also had a focal length 1.32 times too small
  (dome_vision I08, fixed).
- **`camera_link` is an optical frame** (z forward, x right, y down). URDF
  joint `base_link_to_camera_link`: xyz `0.13 0 0.075`, pitched 4.0 degrees
  down. The TF comes from dome2's `base.launch.py`, not from dome_vision.
- **The floor is a flat plane to within a few millimetres out to 1.5 m**, so
  a height cut-off of about 3 cm is workable there. Past 2.5 m it is too
  noisy.
- **Camera pose, checked 2026-12-10:** lens 145 mm above the floor by tape;
  floor fits give 142 mm and 3.9 to 4.15 degrees of pitch. The URDF was 5.0
  and is now 4.0. The 0.3 degree spread between fits is 8 mm of floor height
  at 1.5 m; allow for it in the height cut-off.
- **The nearest floor the camera sees is 0.44 m ahead of `base_link`**
  (0.27 m ahead of the robot's edge). Closer low obstacles are below the
  image. Depth itself reads down to 0.2 m (an object at 20 cm read 209 mm).
- **Corrected 2026-12-10:** an earlier version of this section said the
  camera sat 4 cm higher than the URDF. That came from the wrong focal
  length.
- **Pi CPU (percent of one core; the Pi has four):** dome_vision 12 with no
  depth subscriber, 23 with one; a Python subscriber that only receives the
  image and strides it costs 16 more. So moving full-size depth over DDS
  costs about 27 before any point cloud is built.

## Floor clutter and its costmap layer (F54, 2026-12-11)

- **`clutter_layer` is separate from `voxel_layer` on purpose.** The lidar and
  the depth camera see over flat clutter and would clear its marks. A layer
  has its own cells; Nav2 merges layers by the highest value.
- **`raytrace_min_range` works in whole cells.** To keep a mark in the blind
  strip under the camera, set it about two cells (0.10 m) past the strip:
  0.30 lost a sock's mark, 0.40 kept it.
- **The floor in view is narrow:** 25 cm wide at 0.44 m ahead, 43 cm at 0.7 m.
  Clutter just to the side is not seen when the robot turns.
- **The trial and its check script** are in `~/tf54_recovered/` on the robot.
  `costmap_trace.py` draws a sock and steps toward it; run it in its own
  `ROS_DOMAIN_ID` with Nav2's standalone costmap node.

## Wanted but not on Kilted (revisit on a Lyrical move)

**Decision 2026-11-23: stay on Kilted for now.** Kilted's EOL is ~Nov–Dec
2026. Lyrical (LTS to May 2031) ships binaries only for Ubuntu 26.04, so a
move means an OS upgrade on the Pi 5 and the remote host — a dome2
stack-level decision.

The items below come from the Nav2 Lyrical announcement and Lyrical release
notes. Nav2 backports some features, so **check each on Kilted's Nav2
1.4.x before treating it as Lyrical-only**.

**Nav2 (Lyrical release)**

- **MPPI delay compensation** — matters if the controller runs on the remote
  host over wifi. Also open-loop mode, asymmetric acceleration limits.
- **Collision monitor toggles, exclusion zones, costmap sources** — a supported
  replacement for our hand `FootprintApproach.enabled` toggle; may help the
  start-wedge (F29), unverified.
- **Inflation layer speedups + optional OpenMP** — CPU relief for whatever
  stays on the robot.
- **IPC / zero-copy in composed bringups** — cheaper on-robot pipelines.
- **Pause/Resume BT node** — pause exploration without cancelling the session.
- **Adaptive goal checker** (coarse then fine criteria) and **Dynamic Window
  Pure Pursuit** for RPP.
- Migration cost when we go: `lifecycle_manager_nav2` rename, namespaced
  behavior-server params, renamed BT nodes. No C++ plugins of ours to port.

**ROS 2 core (Lyrical)**

- **rclpy asyncio + new lower-CPU executor** — could replace the explorer's
  blocking `execute_explore` + `MultiThreadedExecutor` + reentrant group.
- slam_toolbox 2.10 (Kilted has 2.9.0); changes not yet reviewed.

**Available on Kilted already — not on this list**

- `rmw_zenoh` is Tier 1 from Kilted on (not installed here yet; only Fast DDS).
