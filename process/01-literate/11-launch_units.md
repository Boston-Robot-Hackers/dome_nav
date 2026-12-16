---
version: "1.5"
generated: "2026-12-15"
covers:
  - dome_nav/launch_units.py
  - launch/robot.launch.py
  - launch/remote.launch.py
  - launch/robot_explore.launch.py
  - launch/robot_nav.launch.py
---

# `launch_units.py` — dome_nav's placeable launch units

## What it is for

dome_nav runs across **two computers**: the Raspberry Pi on the robot and a
remote ROS 2 host (the VM). Where each node runs is part of the architecture:
some must stay on the robot, some may go either way.

This module groups dome_nav's nodes into **units**, each placed as one, and
gives every unit one function that starts it. Two thin launch files offer the
units that can run on their side:

- **`robot.launch.py`** offers every unit that can run on the robot: `slam`,
  `slam_localize`, `nav2`, `explorer`, `announcer`, `depth_cloud` and `floor_clutter`.
- **`remote.launch.py`** offers `slam` and `explorer` (`REMOTE_UNITS`).

A **mode** (slam, explore, nav) is not a launch-file concept here. It
is a *combination of units* chosen in dome2: its `explore.launch.py` includes
`robot.launch.py` once per unit, and the explorer can instead come from
`station.launch.py` on the remote.

## How the pieces fit

```mermaid
flowchart TD
    D2R[dome2 explore, navigate, vm_sim launch files<br/>one include per unit, with unit=...] --> RL[dome_nav robot.launch.py<br/>ROBOT_UNITS]
    D2M[dome2 station.launch.py<br/>explorer unit] --> ML[dome_nav remote.launch.py<br/>REMOTE_UNITS]
    RL --> SU[launch_units.start_unit<br/>checks unit is offered]
    ML --> SU
    SU --> S[start_slam<br/>slam_toolbox + slam_manager]
    SU --> SL[start_slam_localize<br/>slam_toolbox localization, saved map]
    SU --> N[start_nav2<br/>nav2_container + navigation_launch.py]
    SU --> E[start_explorer<br/>explorer_manager_node]
    SU --> A[start_announcer<br/>event_announcer_node]
    SU --> DC[start_depth_cloud<br/>depth_cloud_node]
    SU --> FC[start_floor_clutter<br/>floor_clutter_node]
```

dome2 includes the **same dome_nav file once per selected unit**, passing a
fixed `unit` argument per include. That is why each include starts
exactly one unit: dome2, not dome_nav, decides the combination.

## The units

| Unit | Starts | Placement |
|------|--------|-----------|
| `slam` | slam_toolbox (upstream include) + `slam_manager_node` | either |
| `slam_localize` | slam_toolbox's `localization_launch.py` on a saved map, which it never changes; no `slam_manager_node` | robot only |
| `nav2` | upstream `navigation_launch.py`, whole, in one container | robot only, for now |
| `explorer` | `explorer_manager_node` | either |
| `announcer` | `event_announcer_node` (speaks `/dome_nav/events`) | robot, next to `speech_output` |
| `depth_cloud` | `depth_cloud_node`: dome_vision's small depth image to points, for low obstacles | robot only |
| `floor_clutter` | `floor_clutter_node`: dome_vision's colour image to clutter points | robot only |

**Why `nav2` is robot-only.** Upstream `navigation_launch.py` starts the
planner and controller *together with* `velocity_smoother` and
`collision_monitor`. The safety stop must not depend on wifi, so the whole
include stays on the robot.

## One argument bundle for every unit

Each unit needs a different subset of the launch arguments: `slam` needs a map
name and sim time, `nav2` only sim time, `explorer` the radii and the map name. Rather than give
each function its own signature, they all take one frozen dataclass:

```python
@dataclass(frozen=True)
class UnitArgs:
    map_name: str
    sim_time: bool
    max_explore_radius: float
    blacklist_radius: float
    log_level: str = "warn"
    sim: bool = False
    explore_params: str = ""
    goals: str = "explorer"

    def __post_init__(self):
        ...  # ValueError for an unknown goals or log_level
```

**`sim`** makes `slam`, `nav2` and `explorer` pick
the Gazebo sim's parameter files (`mapper_params_online_async_sim.yaml`,
`nav2_params_explore_sim.yaml`, `explorer_sim.yaml`); it is separate from
`sim_time`, which is only the clock, so a bag replay can use sim time with the
real parameters. **`explore_params`** names a params file in dome_nav's `config/`
to tune the explorer with in place of the built-in settings. **`goals`** says
who sends Nav2 its goals: `explorer` (any heading within 0.5 m) or `person`
(0.25 m and 0.25 rad), for goals clicked in rviz. Each is validated **once, at the boundary**,
when the bundle is built, so a typo fails the launch instead of reaching
Nav2.

This keeps `UNITS` a *uniform dispatch table* — every value has the shape
`(bl, unit_args) -> None` — which is what lets `start_unit` look a unit up by
name without special cases.

## Dispatch and validation

```python
def start_unit(bl, unit: str, allowed: tuple[str, ...], unit_args: UnitArgs) -> None:
    if unit not in allowed:
        raise ValueError(f"unknown unit {unit!r}; valid units: {', '.join(allowed)}")
    UNITS[unit](bl, unit_args)
```

The **`allowed` tuple belongs to the caller**, not to this module. `UNITS`
says what dome_nav *can* start; each launch file says what it *offers*. So
asking `remote.launch.py` for `nav2` fails loudly even though `nav2` is a real
unit — placement is enforced at the file boundary, where it is decided.

**Map-name checks are per unit.** `slam`, `slam_localize` and `explorer` call
`require_map_name`; `nav2`, `announcer`, `depth_cloud` and `floor_clutter`
don't, so `bl dome_nav robot.launch.py --unit nav2` works without inventing a
map name. dome2 forwards `--map_name` to every include, so in normal use the
check only fires on a forgotten argument.

## How upstream launch files are started

`slam`, `slam_localize` and `nav2` all start someone else's launch file. Two
faults of the obvious way shape how:

- **Upstream launch files run as `ros2 launch` processes.** `bl.include` would run
  them in a fork of the launcher, which can freeze when it creates its first ROS
  node, leaving Nav2's container empty.
- **Their nodes don't use Fast DDS shared memory.** With it, slam often hears no
  scans, and a Nav2 crash can leave it locked for every ROS program on the
  computer. `NO_SHARED_MEMORY` sets `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`; other nodes
  still reach these over the network.

```python
def start_ros2_launch(bl, package: str, launch_file: str, **launch_args: str) -> None:
    arguments = [f"{name}:={value}" for name, value in launch_args.items()]
    bl.process(
        ["ros2", "launch", "--noninteractive", package, launch_file, *arguments],
        name=f"{package}_launch",
        env=NO_SHARED_MEMORY,
    )
```

## Duck-typed `bl`

The functions take the shared `BetterLaunch` instance but **never import
better_launch**. They only call `bl.find`, `bl.node` and `bl.process`:

So `test_launch_units.py` can pass a small recording fake and check each unit's
exact nodes, processes and params, with no launch framework or ROS graph.

Note the two spellings of sim time. Upstream ROS launch files take `use_sim_time`
as a **string** (`"true"`/`"false"`), while better_launch's `node` takes a
**bool**. The launch argument is always `sim_time: bool`; each unit converts at
its edge.

### `slam_localize`: a saved map, read only

`start_slam_localize` is `start_slam`'s sibling for driving on a saved map. It
differs in three deliberate ways:

- **It starts upstream `localization_launch.py`**, with params from
  `localize_params` (chapter 15): `mode=localization`, the map file, and a start
  pose of (0, 0, 0).
- **There is no `slam_manager_node`.** slam_manager saves the map at shutdown,
  and here that would **write over the saved map** with a localization session.
- **The robot is taken to be at the map's (0, 0)**, which is where odometry was
  zero, until `/initialpose` (rviz's "2D Pose Estimate") says otherwise.

### Nav2 in one process

The Nav2 servers run as **components in one container**, not as 11
processes. Every ROS process is its own DDS participant, and participants
discover each other pairwise, so discovery traffic grows roughly with the
square of the process count. With 11 processes it overloads the Pi.

- The unit starts the container itself, then tells upstream
  `navigation_launch.py` to load its servers into it by name.
- The container gets the params file too, as upstream `bringup_launch.py`
  does, because composed nodes read their parameters through it.
- `component_container_isolated` gives each component its own executor
  thread, so a busy controller should not starve the planner.
- **The cost:** a crash in any server takes down all of Nav2.

```python
params_file = bl.find(
    "dome_nav", NAV2_SIM_CONFIG if unit_args.sim else NAV2_EXPLORE_CONFIG
)
if unit_args.goals == "person":
    params_file = person_goal_params(params_file)
```

The config is the explore one, real or sim. With `goals="person"`,
`person_goal_params` (chapter 15) swaps in a copy with tighter goal tolerances, so
there is still only one tuned Nav2 config.

`log_level` goes to upstream `navigation_launch.py`, which turns it into
`--ros-args --log-level` on every Nav2 node. The default `warn` keeps
the terminal down to dome_nav's own events. slam_toolbox's upstream launch has
no such argument, so the `slam` unit can't quiet it the same way.

## The explorer unit and its tuning

`start_explorer` picks the explorer's tuning in one of three ways: a params
file named by `explore_params`, else the sim's `explorer_sim.yaml` when `sim` is
set, else the built-in `EXPLORER_PARAMS` dictionary for the real robot. With a
file, the dictionary is left out entirely.

`EXPLORER_PARAMS` deliberately differs from the dataclass defaults. The comment
in the source lists them: `min_frontier_dist` 0.5 against 1.3,
`preferred_goal_distance` 2.0 against 1.0, `min_frontier_size` 10 against 15,
`frontier_buffer_cells` 0 against 2, `clearance_margin_m` 0.20 against 0.05, and
two switched on: `min_goal_dist_m` 0.6 (it must exceed Nav2's
`xy_goal_tolerance` of 0.5) and `use_path_distance` (a straight line sent goals
behind walls). `look_pass` is set `False` there. The clearance floor works out
to 0.37 m, because goals within about 0.2 m of a wall end in a collision-monitor
hold on the robot, so passages narrower than about 0.74 m yield no goal inside
them.

## The simulation's parameter files

dome2's `vm_sim.launch.py` starts Gazebo and the robot, then includes the `slam`,
`nav2` and `explorer` units with `sim=True`. That swaps in three files from
`config/`:

| File | How it differs from the robot's |
|---|---|
| `mapper_params_online_async_sim.yaml` | Rebuilds `/map` every 1 s instead of 10, and takes a new scan after a small turn, so the map grows smoothly |
| `nav2_params_explore_sim.yaml` | A different planner (`NavfnPlanner`, not `SmacPlanner2D`), other costmap sizes and inflation, and higher speed limits |
| `explorer_sim.yaml` | Replaces `EXPLORER_PARAMS`: for example `min_frontier_size` 5 instead of 10, `clearance_margin_m` 0.05 instead of 0.20, and `use_path_distance` off |

`worlds/` holds the Gazebo worlds, and `utils.py` the spawn point in each
(chapter 1).

## Why the launch files stay separate

`robot.launch.py` and `remote.launch.py` look almost identical, which invites
merging them. They can't be: **better_launch reads launch arguments by parsing
each file's entry-function signature**, so every file needs its own literal
`@launch_this` function. Defaults must be literals for the
same reason. The duplication is confined to those signatures; everything with
behaviour lives here.

## Two launch files outside the units

- **`robot_explore.launch.py`** starts slam_toolbox, Nav2, slam_manager and the
  explorer in one file. dome_mission's `mission_explore.launch.py` includes it. It
  takes the explorer's settings from `EXPLORER_PARAMS`, but it uses plain
  `bl.include` and shared memory, so it has neither protection described above.
- **`robot_nav.launch.py`** is meant to start `map_server`, AMCL and Nav2 on a
  fixed map, `basement1`. CLAUDE.md records that it does not work, because its Nav2
  parameters don't match the installed ROS release (Kilted).

## Observations

- **`robot_explore.launch.py` repeats what the units do**, without their start-up
  protections. Including the units instead would remove the duplicate.
- **A sim run does not test the robot's tuning.** Path distance is off in the sim,
  and nothing checks that a change to one explorer config is considered for the
  other.
- **`nav2` has only the explore config.** Tuning for driving on a saved map, beyond
  the goal tolerances, would need a config argument or a second unit.
