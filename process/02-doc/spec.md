# dome_nav — Spec

**Rewritten 2026-11-23** after a months-long gap. Items marked **OPEN** are
decisions not yet made; they are collected at the end.

## Purpose

dome_nav is the navigation layer of the DOME robot: **navigation primitives
only**. It owns SLAM, map persistence, localization, Nav2 configuration and
autonomous frontier exploration, and exposes them as ROS actions for other
packages to sequence.

It also derives **offline map products** from a saved map (see *Map
products*). That work runs after a session, not during navigation.

It does not decide *what* the robot should do. Mission sequencing, `/intent`,
voice and CLI commands live in **dome_mission** (F35).

### Goals

- Build a map of an unknown indoor space with no teleop (`explore` mode), or
  by teleop (`slam` mode).
- Navigate within a saved map (`nav` mode).
- Derive offline map products from a saved map: rooms and doors first (see
  *Map products*).
- Report outcomes truthfully — e.g. exploration "done" vs "blocked" are
  distinct results, never conflated.
- One code path for sim and real; they differ only in ROS params and launch.
- Pure, ROS-free core logic, unit-testable without rclpy.
- **Node placement is part of the architecture.** Each node is designed to run
  on the robot only, on the remote host only, or on either (see *Node
  placement*).

### Non-goals

- Running the whole stack on the robot. Heavy work may be offloaded to the
  remote host.
- Mission logic, `/intent`, voice or CLI (dome_mission).
- Semantic / object mapping (dome_semantic, F33). dome_nav never depends on
  `dome_semantic_msgs`.
- Outdoor or GPS navigation (future; see *Localization*).
- Optimal-coverage exploration.
- Escaping from a start pose wedged against an obstacle (F29 deferred) — the
  robot must start in free space.
- Choosing the ROS middleware (see *Platform*).

---

## Platform

- **ROS 2 Kilted** on Ubuntu 24.04. Decided 2026-11-23 to stay on Kilted for
  now despite its ~end-2026 EOL. Features wanted from Lyrical are listed in
  `notes.md` → *Wanted but not on Kilted*.
- **Robot:** Raspberry Pi 5 (4 cores, 16 GB).
- **Remote host:** the dev VM (8 vCPUs, on an M4 Pro Mac host). Sibling
  packages' `remote.launch.py` files call it "the remote computer (the VM)".
  **OPEN:** confirm it is the intended remote host for nav, not just dev.
- **Middleware-agnostic.** dome_nav uses only standard rclpy APIs and must work
  on the default RMW. The middleware (Fast DDS today; `rmw_zenoh` is a
  candidate for the two-machine link) is a stack-level choice owned by dome2.
  Live verification is done on whichever middleware is deployed.

---

## Node placement

| Node | Placement | Reason |
|------|-----------|--------|
| Base drivers, lidar, IMU, EKF / odom (dome2, linorobot2) | Robot only | Hardware, tight timing loop |
| `collision_monitor` | Robot only | Safety stop must not depend on wifi; last stage, publishes `/cmd_vel_nav2` to dome2's `twist_mux` |
| `velocity_smoother` | Robot only | Feeds `collision_monitor` (`cmd_vel_smoothed`) |
| Nav2 controller (MPPI) | Robot only, for now | Ships in one `navigation_launch.py` with the safety stop; Nav2 split deferred. Later: either (latency-sensitive) |
| Nav2 planner, behavior server, bt_navigator | Robot only, for now | Same; later either (not time-critical) |
| `slam_toolbox` | Either | Heavy; needs timely `/scan` + TF |
| `slam_manager_node` | Either | Where it runs is where maps are saved (**OPEN**) |
| `explorer_manager_node` | Either | 1 Hz, latency-tolerant; pulls full grids while exploring |
| `map_server`, `amcl` (`nav` mode) | Either | — |
| `depth_cloud` (`depth_cloud_node`, F37) | Robot only | Feeds the local costmap; the cloud is too big to send over wifi |
| `floor_clutter` (`floor_clutter_node`, F54) | Robot only | Feeds the local costmap; needs the colour image at full rate |

**Placement maps onto dome2's launch files** (decided 2026-11-23; dome2's
files redone 2026-12-05, its F13):

- dome2's robot files (`explore.launch.py`, `semantic.launch.py`) include
  **sub-launches that can run on the robot** — robot-only and either.
- dome2's `station.launch.py`, for the remote computer, includes
  **sub-launches that can run remotely** — remote-only and either.
- An "either" sub-launch (the explorer) is a boolean on **both**:
  `--explorer False` on the robot and `--explorer True` on the remote.
- Robot-only units (e.g. the safety stop) appear only in `robot.launch.py`, so
  they can't be placed remotely by mistake.

This makes the **placeable unit** a design decision: each unit must be a
separately includable sub-launch. See *Launch files* for what that requires of
dome_nav.

---

## Modes

A **mode** is a combination of **launch units** (F36), chosen by a dome2
launch file. dome_nav's launch files start one unit per include (`--unit`);
they have no notion of a mode.

| Mode | Units | Started by |
|------|-------|------------|
| `slam` | `slam` | `bl dome_nav robot.launch.py` (dome2 has no slam-only file) |
| `explore` | `slam` + `nav2` + `explorer` | dome2's `explore.launch.py` (or with `--explorer False`, and `station.launch.py --explorer True` on the remote) |
| `nav` | `localization` + `nav2` | after F36 TF36.3 |

The older letters Mode A / E / B, in historical docs, mean slam / explore /
nav.

### `slam` — teleop map build

**Launches:** `slam_toolbox` (upstream `online_async_launch.py`),
`slam_manager_node`. **No Nav2.** The robot is driven by teleop.

**Units:** `slam`. **Args:** `--map_name <name>` (required), `--sim_time`.

**Outputs:** `/map` (OccupancyGrid), `/dome_nav/slam_status` (String,
`"mapping"` once the first map arrives), `map → odom` TF, saved map (see *Map
persistence*).

### `explore` — autonomous map build

**Launches:** `slam_toolbox`, Nav2 (`navigation_launch.py` with
`nav2_params_explore_real.yaml`), `slam_manager_node`,
`explorer_manager_node`.

**Units:** `slam` + `nav2` + `explorer`. **Args:** `--map_name <name>`
(required), `--max_explore_radius` (0 = unlimited), `--blacklist_radius`.

**Behavior:** idle until an `ExploreArea` goal arrives, then repeatedly picks a
frontier goal and sends it to Nav2 until the session ends (see *Exploration*).

`robot_explore.launch.py` starts the same nodes in one file. It is a known
exception to the stack convention and is deleted once explore through units
has been demonstrated (F36 TF36.5).

### `nav` — navigation in a saved map (`robot_nav.launch.py`, until F36 TF36.3)

**Launches:** `map_server` + `amcl` (`localization_launch.py`), Nav2
(`navigation_launch.py`, no docking server).

**Inputs:** a saved map — **currently hard-coded to
`~/.dome/slam_maps/basement1.yaml`**, not a launch arg.

Callers send Nav2 `NavigateToPose` goals directly (dome_mission does this for
go-to-label). dome_nav adds no wrapper node in `nav` mode.

**Known blocked:** `nav2_params_real.yaml` and
`nav2_params_localization_real.yaml` were never migrated to Kilted
and will be replaced, not repaired: nav mode will use the explore config.

**Target:** units `localization` + `nav2` (F36 TF36.3).
`robot_nav.launch.py` is a known exception until then.

### Sim (dome2's `vm_sim.launch.py`)

The sim combines DOME packages, so it lives in dome2 (F06). It includes this
package's `robot.launch.py` units with `--sim True`, which selects
`mapper_params_online_async_sim.yaml`, `nav2_params_explore_sim.yaml` and
`config/explorer_sim.yaml`. `sim` is separate from `sim_time` (only the
clock), so a bag replay keeps the real params. dome_nav's own `sim_*.launch.py`
files and sim URDFs were deleted on 2026-12-10.

---

## Launch files

dome_nav follows the DOME stack convention in
`dome2/stack/launch_conventions.md` (decided in dome2 F05, 2026-11-17; checked
by dome2's `test/test_launch_conventions.py`). What it means for dome_nav:

- **Two files at most:** `robot.launch.py` for nodes on the robot,
  `remote.launch.py` for nodes on the remote host. No other file names.
- **Variants are arguments, not files.** Each file takes `--unit`; modes are
  dome2 option sets (see *Modes*). `robot_explore.launch.py` and
  `robot_nav.launch.py` are known exceptions until F36 TF36.5 / TF36.3.
- **Own nodes only.** A dome_nav launch file starts dome_nav's nodes plus
  outside packages (`slam_toolbox`, `nav2_bringup`). It never includes
  another DOME package. Combining packages is dome2's job: its
  `LAUNCH_FILES` map `slam`, `nav2` and `explorer` to dome_nav's files with a
  per-entry `unit` argument (dome2 F10).
- **Forwarded arguments keep one meaning stack-wide.** dome2 forwards
  `--sim_time` (bool) and `--map_name` (str). dome_nav must use those exact
  names and types — `sim_time`, never `use_sim_time`, which collides with
  better_launch's own switch.
- **better_launch only**, literal defaults, plain types (no `X | None`), every
  argument documented in the entry function's docstring. Entry function named
  after the file (`robot_launch`, `remote_launch`).
- **Lifecycle nodes must reach `active`.** This includes `slam_toolbox`,
  which on Kilted sometimes stays `inactive` (I36).
- **Only demonstrated configurations** stay; anything unshown is deleted.

### What the placement rule asks of dome_nav

- **`remote.launch.py`** (decided 2026-11-23, added in F36) offers the
  remote-capable units, `slam` and `explorer`. Both files call the shared
  `dome_nav/launch_units.py`, so they can't drift.
- **Nav2 stays whole for now** (decided 2026-11-23: hold off). Upstream
  `navigation_launch.py` starts the controller, `velocity_smoother` and
  `collision_monitor` together, and we keep including it whole. Because it
  contains the robot-only safety stop, **the `nav2` unit is robot-only until
  Nav2 is split**. Splitting it (to place the planner/controller remotely) is
  deferred.
- **The `nav2` unit runs as one process** (F42, 2026-11-30). `launch_units`
  starts a `nav2_container` and upstream loads its servers into it as
  components. As 11 processes, each with its own DDS participant, their
  discovery traffic overloaded the Pi (I19).
- **`slam` and `nav2` run upstream's launch files as `ros2 launch` processes,
  without Fast DDS shared memory** (2026-12-12; I31, I36). They start the same
  way on every computer, the sim included.
- **One file, several units** — fixed by dome2 F10's per-entry launch
  arguments: `("dome_nav", "robot.launch.py", {"unit": "nav2"})`.
- **Double starts are the operator's responsibility** (decided 2026-11-23).
  Selecting the same unit on both sides starts it twice (two `slam_toolbox`s,
  two TF publishers). No guard is built.

---

## Interfaces

### Actions served

- **`/explore_area`** — `dome_nav_msgs/action/ExploreArea` (`explore` mode, sim).
  - Goal: `map_name` (empty = the running session's map).
  - Feedback: `frontiers_remaining`, `explored_area_m2`, `current_goal` (map
    frame).
  - Result `outcome`: `EXPLORED_DONE` (no frontier left that the explorer
    would ever send), `STOPPED` (goal cancelled), `NO_TARGETS_BLOCKED`
    (a frontier remains that it would send, and cannot).
  - Result `unentered` (F47): the places seen but not entered this session,
    each with its position, entrance and gap width.
  - One session at a time; a second goal is rejected while exploring.
  - Cancel = "explore stop".

### Actions used

- Nav2 `navigate_to_pose` (explorer → Nav2).

### Published

- `/map` (OccupancyGrid) — slam_toolbox (`slam`, `explore`) or map_server (`nav`).
- `/dome_nav/slam_status` (String) — `slam_manager_node`.
- `/dome_nav/save_map` (`std_srvs/Trigger` service) — `slam_manager_node`;
  see *Map persistence*.
- `/explore/status` (String, JSON) — explorer state, goal count, blacklist
  size, current goal and distance.
- `/explore/markers` (MarkerArray) — frontiers yellow, blacklist red, goal cyan.
- `/dome_nav/events` (String, JSON) — one row per *important* event from the
  explorer and slam_manager, identical to the telemetry row (F38).
- `/announcement` (`dome_voice_msgs/Announcement`) — `event_announcer`'s spoken
  phrase for each event (`announcer` unit, robot). dome_voice speaks it.
- `/dome_nav/depth_points` (PointCloud2, frame `camera_link`) — the
  `depth_cloud` unit, from dome_vision's small depth image (F37): every
  second reading and row, about 5 times a second (I42). The local costmap
  clears with it.
- `/dome_nav/depth_marks` (PointCloud2, frame `camera_link`) — the same
  unit: only readings inside the marking band (4 to 30 cm high, within
  1.5 m) within 3 cm of the same place in the room for 5 frames in a row,
  thinned to one per 2.5 cm cube, about 5 times a second (I42). The local
  costmap marks with it. The filter removes most stray marks on an empty floor.
- `/dome_nav/clutter_marks` and `/dome_nav/clutter_clear` (PointCloud2, frame
  `camera_link`) — the `floor_clutter` unit (F54): floor points judged
  cluttered, and judged clean with no clutter nearer. The local costmap's
  `clutter_layer` marks and clears with them.
- `/dome_nav/clutter_overlay/compressed` (CompressedImage) — the same unit:
  the camera image with clutter in red, for a person. Drawn only while
  something subscribes.
- `map → odom` TF — slam_toolbox (`slam`, `explore`) or amcl (`nav`).

### Subscribed

- `/scan` (LaserScan), `/odom` (Odometry), TF `odom → base_link` — from the
  robot base (dome2 / linorobot2).
- `depth_cloud` unit: `/oak/depth_small` and `/oak/depth_small/camera_info`
  from dome_vision. Optional: without dome_vision the unit publishes
  nothing and Nav2 runs as before.
- `floor_clutter` unit: `/oak/image/compressed` and `/oak/camera_info` from
  dome_vision. Optional in the same way.
- Explorer, only while a session runs: `/map`, `/global_costmap/costmap`,
  `/local_costmap/costmap`, TF `map → base_link`.

dome_nav does **not** subscribe to `/intent` and has no `nav_status` topic
(both removed in F35).

---

## Exploration

- **Algorithm:** pluggable (`explore_algorithm` param; default `frontier`,
  also `hello` for testing). Frontier selection is a filter + weighted-scorer
  pipeline (F31): size / range / blacklist filters; distance-to-preferred,
  clearance and optional path-novelty (F15) scorers. Goals are inset toward
  the robot and skipped if they land on a lethal costmap cell (F27).
- **Path distance (F30):** with `use_path_distance` on, a candidate's
  distance is the length of a drivable path to it on the map, not the straight
  line. Candidates no path reaches are dropped, the goal is inset along the
  path, and the goal timeout uses the path length. On for the real robot
  since 2026-12-04, set in `EXPLORER_PARAMS`; off in the parameter
  defaults. If the
  robot's own map cell has no drivable cell within 0.3 m, that decision uses
  straight-line distance.
- **Recovery within a session:** failed or timed-out goals are blacklisted;
  capped retries. **Stuck detection** (no progress for 20 s) is the main way a
  hopeless goal ends. The **goal timeout** is only a ceiling that grows with
  goal distance: 30 s plus the distance at 0.1 m/s, the speed measured on the
  robot (F41).
- **Route recheck (I38):** with `use_path_distance` on, each new `/map` is
  checked for a path to within 0.3 m of the current goal. With none, the goal
  ends as `unreachable` and the next is picked. It is not blacklisted, so it can
  be picked again if the way opens.
- **Ending:** `EXPLORED_DONE` when the algorithm finds no frontiers, or
  after a patience window in which every frontier left is *settled* (too
  small, its goal under the clearance floor, the robot already at it, or
  with path distance on, no path reaching it) **and has been looked at**.
  - **The last pass (F47):** before ending, the robot visits a look point for
    each settled edge of 5+ cells: reachable, at least the clearance floor
    from walls, with a clear line to half the edge, within 3 m. Nearest
    first; one look covers every edge it sees. After each look, normal goals
    come first again. The pass is capped (`look_max_count` 15, `look_max_s`
    300 s) and is off unless asked for (`look_pass`, default off since
    2026-12-08).
  - **A spot near each frontier (I38):** with `look_pass` off, `near_frontier_m`
    (0.5 in `EXPLORER_PARAMS`, default 0, off) does the same for fewer edges:
    only those as big as a usable frontier, from within that distance.
  - **An edge is looked at once**, unless the map near it has changed since.
  - **Seen but not entered:** a settled edge that still has open space
    beyond its gap after the look is listed in the result, with its
    position, entrance and gap width. Kept for the session only.
  - `look_on_the_way_m` (default 0, off): look at a settled edge whose look
    point is within that path distance before the next normal goal.

  `NO_TARGETS_BLOCKED` after the patience window when any frontier left is
  refused for another reason: blacklisted, refused by the costmap, or
  beyond `max_frontier_dist`.
- **Precondition:** start in free space, ≥ 0.2 m from obstacles (start-wedge,
  F29 deferred).
- **Start occupied** (F46): the global costmap's static layer treats the
  cells under the robot as free (`footprint_clearing_enabled`), so a map
  error under the robot does not block planning. Nav2 applies that only
  when a new `/map` arrives, so after a *"Start occupied"* abort the
  explorer sends no goal until a newer map has arrived and settled (3 s),
  or 15 s have passed. Three such aborts from one pose still end the
  session as blocked.
- **Telemetry:** one JSON file per session in `~/.dome/telemetry/` (F17),
  created at its first row. `goal_sent` and `no_frontier` rows carry
  `rejected`: the candidates the node dropped on that tick, each with
  position, reason (`lethal` or `outside_costmap`) and costmap cost (F45).
  **A session writes one `session_end`.** Its `frontiers_left` counts the
  frontiers of usable size, inside the radius, at the last pick (null before
  one); the spoken ending gives it too (I38).
- **Decision record:** beside it, `<telemetry stem>.decisions.jsonl` holds one
  line per goal sent: the map, robot pose, blacklist, tuning and the top
  candidates with their score components (F41). `tools/explore_report.py`
  prints a per-goal report from telemetry; `tools/explore_replay.py` re-runs
  alternative scorers on the recorded decisions.
- **Snapshots:** beside it, `<telemetry stem>.snapshots.jsonl` holds the map
  and the global costmap at moments worth explaining (F45). The
  `costmap_snapshots` parameter sets when:
  - `failures` (default): a goal that was not reached, and the first tick of
    a no-frontier streak and the tick its patience runs out on;
  - `all`: also every goal sent;
  - `off`: never.
- **Idle cost:** TF listener and grid subscriptions exist only during a
  session.

---

## Map persistence

- Location: `~/.dome/slam_maps/<map_name>` on the machine running
  `slam_manager_node`.
- Files: `<name>.posegraph` + `<name>.data` (slam_toolbox pose graph, needed to
  resume) and `<name>.pgm` + `<name>.yaml` (occupancy grid, for `nav` mode's
  map_server; `export_legacy_map`, default on).
- **Resume:** on activate, `slam_manager_node` loads `<name>.posegraph` if it
  exists, so re-running a map name **continues** that map. A missing file maps
  fresh.
- **Save timing** (F44):
  - once when the first `/map` arrives;
  - **when an exploration session ends, whatever the outcome:** the explorer
    calls `/dome_nav/save_map`;
  - on shutdown (SIGINT or SIGTERM), if `slam_toolbox` is still answering.
    **When the dome2 launch stops the whole stack it is not** (F55), so do
    not rely on this save.
- **`/dome_nav/save_map`** (`std_srvs/Trigger`, served by
  `slam_manager_node`) saves now. The reply says only whether a save was
  started; `map_saved` or `map_save_failed` on `/dome_nav/events` reports
  how it ended. Also the operator's manual save in teleop mapping.
- `map_start_at_dock: true` — every map starts at the dock origin; resume
  matches the graph's first node.

---

## Map products

Added 2026-12-08 (F48). The plan behind it is `design-survey.md`: a
*hierarchical map* of rooms, doors and obstacles, built from a finished map.

- **Offline only.** A map product is computed from a saved map, after the
  session. Nothing here runs while the robot navigates.
- **No node and no interface.** The builder is ROS-free modules and a
  command; it adds no topic, service, action or message.
- **It reads, never writes, the saved map.** Products go in their own files
  beside it.
- **First product: rooms and doors.**
  - A *door* is a narrow place whose wall-to-wall cut splits the free floor
    into two parts, each at least a minimum area. A gap between pieces of
    furniture is not a door: the floor stays joined round them.
  - Along a passage many neighbouring cuts split the floor the same way.
    **The door is the narrowest of them** (F48, TF48.2).
  - A *room* is a part of the free floor left when every door is cut. It has
    an id, an area, a centroid and its doors. **A room is designated by its
    centroid;** the file carries no outline.
  - **Files:** `<map>.rooms.yaml` and `<map>.rooms.png` beside the saved
    map, written by `tools/build_rooms.py <map>`. The picture is drawn from
    the saved map and the file alone.
  - **Known limits:** two rooms joined by more than one door read as one
    room; a map with smeared or doubled walls may yield no door, or a wider
    one.
- **Not here:** naming rooms or objects (dome_semantic), and deciding where
  to go (dome_mission).

---

## Real robot velocity limits (hardware spec)

Source of truth for velocity limits and deadbands in the
`nav2_params_*_real.yaml` configs (MPPI `vx_max`/`vx_min`/`wz_max`,
`velocity_smoother` `max_velocity`/`min_velocity`/`deadband_velocity`,
`behavior_server` rotational limits). Keep those configs in sync.

| Axis | Min (motor floor) | Max |
|------|-------------------|-----|
| Linear (forward/backward) | 0.1 m/s | 0.6 m/s |
| Angular (turning)         | 0.3 rad/s | 1.4 rad/s |

- **Min** — slowest speed the robot can execute; lower commands produce no
  motion. Note `deadband_velocity` *zeros* sub-threshold commands and must stay
  `[0.0, 0.0, 0.0]` (see `notes.md`, Bug 1).
- **Max** — hardware ceiling; MPPI and velocity_smoother caps must not exceed
  it.

---

## Localization — swappable for outdoor use (future)

Localization is a launch-time choice, not an API. Indoor: AMCL
(`robot_nav.launch.py`). Outdoor (future, not designed):
`robot_localization` EKF + GPS/RTK + IMU. Nav2 and `NavigateToPose` are
unchanged either way.

---

## Testability

- **Unit (no ROS):** pure modules — `explore_context.py`,
  `frontier_explorer.py`, `path_distance.py`, `frontier_params.py`,
  `frontier_algorithm.py`, `hello_world_algorithm.py`,
  `explore_diagnostics.py`, `decision_record.py`, `explore_report.py`,
  `decision_replay.py`, `launch_units.py` — tested without rclpy;
  `test_ros_free_modules.py` fails if a ROS import creeps into the first
  ten. ROS-side adapters (`ros_params.py`,
  `costmap_diagnostics.py`, `explore_markers.py`) are tested where ROS exists. Launch
  files are tested with a stub better_launch (`test_launch_files.py`). Node tests mock ROS
  interfaces. Run with `python3 -m pytest test/`.
- **Live-stack tests** (`test_map_validation.py`) need a running robot or sim
  and fail without one.
- **Without dome_mission:** drive exploration with
  `ros2 action send_goal /explore_area ...` and navigation with Nav2's
  `navigate_to_pose` directly.

---

## Interfaces with other DOME packages

| Package | Relationship | Required? |
|---------|--------------|-----------|
| dome2 | Robot base launch (drivers, control); stack-wide launch convention and middleware choice | Yes (real robot) |
| linorobot2 | URDF, TF tree, odometry, lidar | Yes |
| dome_nav_msgs | `ExploreArea` action definition | Yes |
| dome_voice_msgs | `Announcement` message, published by `event_announcer` (F38) | Yes (build) |
| dome_voice | Its `speech_output` speaks our `/announcement`s | No |
| dome_mission | Calls `ExploreArea` and `NavigateToPose`; owns `/intent` | No |
| dome_semantic | Uses dome_nav's `map` frame TF to pin objects | No |
| dome_control | No direct interface since F35 (goes through dome_mission) | No |

---

## Floor hazards (wanted; only the first is designed)

Added 2026-12-10. The 2D lidar sees one slice about 0.175 m above the
floor, so the floor itself is unseen. Three things are wanted, in the order
they are understood.

- **Low obstacles (F37, in progress).** Anything about 3 cm or taller and
  below the lidar plane is marked in the local costmap from the OAK-D's
  depth, through a small depth image from dome_vision (dome_vision/F73).
- **Wires and flat clutter (F54, in progress).** A cable is
  5 to 8 mm tall, which is inside the depth noise on the floor (TF37.0), so
  depth cannot see it. F54 judges the floor from 0.44 to 0.7 m ahead in the
  colour image, without naming the object: a large even region, or the
  boundary between two, is free, and anything else is marked. A busy
  patterned rug is therefore mostly marked.
  Naming it could later come from open-ended object discovery (dome2
  `design-object-discovery.md`).
- **Carpet (partly in F54).** Carpet is not an obstacle and depth does not
  show it. F54 must tell a carpet edge from clutter so the robot may cross
  it. Driving differently on carpet is still wanted and not designed;
  candidate signals are floor texture and the robot's own motion (odometry
  against scan match, IMU, motor current).

**Boundaries that hold for all three:**

- dome_nav consumes topics; it does not run the camera or an object
  detector. F54 is the one exception that reads the colour image: it names no
  object.
- Hazards go into the **local** costmap only, so the robot steers around them
  while the global route ignores them.
- F54 has its own costmap layer. The lidar and the depth camera see over flat
  clutter and would clear its marks in a shared layer.
- Nav2 must still run without dome_vision: every such source is optional.
- A ToF ring (Pololu VL53L8CX carriers) is under consideration for the near
  field and the rear, where the camera is blind. It would feed the same
  costmap sources. Not decided.

---

## Open decisions

1. **Remote host:** confirm the dev VM is the intended remote host for nav.
2. **Placement:** where `slam_manager_node` (and so the saved maps) lives.
   (Nav2 is robot-only until it is split.)
3. ~~**Placeable units**~~ — proposed in **F36** (dome_nav units `slam`,
   `nav2`, `explorer`, `localization`; `robot.launch.py` + new
   `remote.launch.py` with `--unit`) and **dome2 F10** (per-entry launch
   arguments). Both await approval.
4. ~~**`explore` launch**~~ — settled: the units `slam` + `nav2` +
   `explorer` (F36).
5. ~~**Save on done**~~ — settled 2026-12-02 (F44): every session end
   saves the map, not only `EXPLORED_DONE`.
6. **`nav` map:** make the map name a launch arg instead of hard-coded
   `basement1`?
7. **Carpet:** is it to be avoided, driven on differently, or only
   recorded in the map? That decides whether it must be seen ahead (camera)
   or can be learned underfoot (motion). See *Floor hazards*.
