---
version: "1.3"
generated: "2026-12-13"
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
  `nav2`, `explorer`, `announcer`, `depth_cloud` and `floor_clutter`.
- **`remote.launch.py`** offers `slam` and `explorer` (`REMOTE_UNITS`).

A **mode** (slam, explore, nav) is no longer a launch-file concept at all. It
is a *combination of units* chosen in dome2: its `explore.launch.py` includes
`robot.launch.py` once per unit, and the explorer can instead come from
`station.launch.py` on the remote.

## How the pieces fit

```mermaid
flowchart TD
    D2R[dome2 explore.launch.py, vm_sim.launch.py<br/>one include per unit, with unit=...] --> RL[dome_nav robot.launch.py<br/>ROBOT_UNITS]
    D2M[dome2 station.launch.py<br/>explorer unit] --> ML[dome_nav remote.launch.py<br/>REMOTE_UNITS]
    RL --> SU[launch_units.start_unit<br/>checks unit is offered]
    ML --> SU
    SU --> S[start_slam<br/>slam_toolbox + slam_manager]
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
| `nav2` | upstream `navigation_launch.py`, whole, in one container | robot only, for now |
| `explorer` | `explorer_manager_node` | either |
| `announcer` | `event_announcer_node` (speaks `/dome_nav/events`) | robot, next to `speech_output` |
| `depth_cloud` | `depth_cloud_node`: dome_vision's small depth image to points, for low obstacles (F37) | robot only |
| `floor_clutter` | `floor_clutter_node`: dome_vision's colour image to clutter points (F54) | robot only |

**Why `nav2` is robot-only.** Upstream `navigation_launch.py` starts the
planner and controller *together with* `velocity_smoother` and
`collision_monitor`. The safety stop must not depend on wifi, so the whole
include stays on the robot until Nav2 is split into composable pieces — a
deliberate deferral, not an oversight.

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

    def __post_init__(self):
        if self.log_level not in LOG_LEVELS:
            raise ValueError(...)
```

`log_level` (F38), `sim` and `explore_params` have defaults, so the existing
positional calls keep working. **`sim`** makes `slam`, `nav2` and `explorer` pick
the Gazebo sim's parameter files (`mapper_params_online_async_sim.yaml`,
`nav2_params_explore_sim.yaml`, `explorer_sim.yaml`); it is separate from
`sim_time`, which is only the clock, so a bag replay can use sim time with the
real parameters. **`explore_params`** names a params file in dome_nav's `config/`
to tune the explorer with in place of the built-in settings. It is validated **once, at the boundary**,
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

**Map-name checks are per unit.** `slam` and `explorer` call
`require_map_name`; `nav2`, `announcer`, `depth_cloud` and `floor_clutter`
don't, so `bl dome_nav robot.launch.py --unit nav2` works without inventing a
map name. dome2 forwards `--map_name` to every include, so in normal use the
check only fires on a forgotten argument.

## Two start-up faults, and how `slam` and `nav2` start now

Two faults found on the robot (I31, I36) changed *how* the two upstream-launch
units are started, and the module docstring records both:

- **Upstream launch files run as `ros2 launch` processes** (I31). `bl.include`
  runs a ROS 2 launch file in a fork of the launcher, which could freeze when it
  created its first ROS node, leaving Nav2's container empty. `start_ros2_launch`
  therefore starts `ros2 launch --noninteractive <package> <file> name:=value...`
  with `bl.process`, as a process of its own.
- **Their nodes don't use Fast DDS shared memory** (I36). With it, slam often
  heard no scans, and a Nav2 crash could leave it locked for every ROS program on
  the computer. `NO_SHARED_MEMORY` sets `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` for
  the slam launch, the Nav2 container and the slam manager. Other nodes still
  reach them as before.

```python
def start_ros2_launch(bl, package, launch_file, **launch_args):
    arguments = [f"{name}:={value}" for name, value in launch_args.items()]
    bl.process(
        ["ros2", "launch", "--noninteractive", package, launch_file, *arguments],
        name=f"{package}_launch",
        env=NO_SHARED_MEMORY,
    )
```

The functions therefore use `find`, `node` and `process` on the shared instance,
and `include` is no longer among them.

## Duck-typed `bl`

The functions take the shared `BetterLaunch` instance but **never import
better_launch**. They only call `bl.find`, `bl.node` and `bl.process`:

```python
def start_nav2(bl, unit_args: UnitArgs) -> None:
    params_file = bl.find("dome_nav", NAV2_EXPLORE_CONFIG)
    bl.node(
        "rclcpp_components",
        "component_container_isolated",
        name=NAV2_CONTAINER,
        param_files=params_file,
        use_sim_time=unit_args.sim_time,
        log_level=unit_args.log_level,
    )
    start_ros2_launch(
        bl,
        "nav2_bringup",
        "navigation_launch.py",
        params_file=params_file,
        use_sim_time=str(unit_args.sim_time).lower(),
        log_level=unit_args.log_level,
        use_composition="True",
        container_name=NAV2_CONTAINER,
    )
```

The params file is the sim's when `unit_args.sim` is set, and the container also
gets `env=NO_SHARED_MEMORY`.

### Nav2 in one process

The Nav2 servers run as **components in one container** (F42), not as 11
processes. Every ROS process is its own DDS participant, and participants
discover each other pairwise, so discovery traffic grows roughly with the
square of the process count. On the Pi that traffic reached 127,000–263,000
loopback packets/s and made exploration unusable (I19).

- The unit starts the container itself, then tells upstream
  `navigation_launch.py` to load its servers into it by name.
- The container gets the params file too, as upstream `bringup_launch.py`
  does, because composed nodes read their parameters through it.
- `component_container_isolated` gives each component its own executor
  thread, so a busy controller should not starve the planner.
- **The cost:** a crash in any server now takes down all of Nav2.

The source's open question is whether one container lowers the Pi's discovery
load enough (see the observations).

`log_level` goes to upstream `navigation_launch.py`, which turns it into
`--ros-args --log-level` on every Nav2 node. The default `warn` is what keeps
the terminal down to dome_nav's own events. slam_toolbox's upstream launch has
no such argument, so the `slam` unit can't quiet it the same way.

That makes the module a *pure adapter boundary*: `test_launch_units.py`
passes a small recording fake and checks each unit's exact includes, nodes
and params without a launch framework or ROS graph.

Note the two spellings of sim time. Upstream ROS launch files take
`use_sim_time` as a **string** (`"true"`/`"false"`), while better_launch's
`node(use_sim_time=...)` and node params take a **bool**. The stack-wide
launch argument is always `sim_time: bool`; each unit converts at its edge.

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

## Why the launch files stay separate

`robot.launch.py` and `remote.launch.py` look almost identical, which invites
merging them. They can't be: **better_launch reads launch arguments by parsing
each file's entry-function signature**, so every file needs its own literal
`@launch_this` function. The duplication is confined to those signatures;
everything with behavior lives here.

## Observations

1. **`EXPLORER_PARAMS` duplicates `robot_explore.launch.py`.** `launch/robot_explore.launch.py`
   and `launch/robot_nav.launch.py` still exist beside the unit launch files.
2. **`nav2` is hard-wired to the explore config.** Nav mode needs
   `nav2_params_real.yaml`; F36 TF36.3 must choose between a config argument
   and a second unit once I13 lands.
3. **`map_persist_path` creates `$DOME_HOME` as a side effect** (`os.makedirs` on the home directory, not on `slam_maps`). Fine at
   launch time, but a pure path function plus an explicit `makedirs` in
   `start_slam` would read more honestly.
4. **Composition's benefit is not recorded in the source.** Whether one
   container lowers the Pi's discovery load enough is not settled by anything in
   this module.
5. **No guard against double starts.** Selecting `slam` on both machines
   starts two slam_toolboxes. Decided to leave this to the operator; worth a
   visible warning in the docs if it bites.
