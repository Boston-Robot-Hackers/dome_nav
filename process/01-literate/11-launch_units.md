---
version: "1.2"
generated: "2026-11-30"
---

# `launch_units.py` — dome_nav's placeable launch units

## What it is for

dome_nav runs across **two computers**: the Raspberry Pi on the robot and a
remote ROS 2 host (the VM). Where each node runs is part of the architecture:
some must stay on the robot, some may go either way.

This module groups dome_nav's nodes into **units**, each placed as one, and
gives every unit one function that starts it. Two thin launch files offer the
units that can run on their side:

- **`robot.launch.py`** offers `slam`, `nav2`, `explorer`.
- **`remote.launch.py`** offers `slam`, `explorer`.

A **mode** (slam, explore, nav) is no longer a launch-file concept at all. It
is a *combination of units* chosen in dome2 with `--options` — explore is
`d sl n e`, or `d sl n` on the robot plus `e` on the remote.

## How the pieces fit

```mermaid
flowchart TD
    D2R[dome2 robot.launch.py<br/>LAUNCH_FILES: slam / nav2 / explorer<br/>each with unit=...] --> RL[dome_nav robot.launch.py<br/>ROBOT_UNITS]
    D2M[dome2 remote.launch.py<br/>LAUNCH_FILES: slam / explorer] --> ML[dome_nav remote.launch.py<br/>REMOTE_UNITS]
    RL --> SU[launch_units.start_unit<br/>checks unit is offered]
    ML --> SU
    SU --> S[start_slam<br/>slam_toolbox + slam_manager]
    SU --> N[start_nav2<br/>nav2_container + navigation_launch.py]
    SU --> E[start_explorer<br/>explorer_manager_node]
```

dome2 includes the **same dome_nav file once per selected unit**, passing a
fixed `unit` argument per entry (dome2 F10). That is why each include starts
exactly one unit: dome2, not dome_nav, decides the combination.

## The units

| Unit | Starts | Placement |
|------|--------|-----------|
| `slam` | slam_toolbox (upstream include) + `slam_manager_node` | either |
| `nav2` | upstream `navigation_launch.py`, whole, in one container | robot only, for now |
| `explorer` | `explorer_manager_node` | either |
| `announcer` | `event_announcer_node` (speaks `/dome_nav/events`) | robot, next to `speech_output` |

**Why `nav2` is robot-only.** Upstream `navigation_launch.py` starts the
planner and controller *together with* `velocity_smoother` and
`collision_monitor`. The safety stop must not depend on wifi, so the whole
include stays on the robot until Nav2 is split into composable pieces — a
deliberate deferral, not an oversight.

## One argument bundle for every unit

Each unit needs a different subset of the launch arguments: `slam` needs a map
name and sim time, `nav2` only sim time, `explorer` all four. Rather than give
each function its own signature, they all take one frozen dataclass:

```python
@dataclass(frozen=True)
class UnitArgs:
    map_name: str
    sim_time: bool
    max_explore_radius: float
    blacklist_radius: float
    log_level: str = "warn"

    def __post_init__(self):
        if self.log_level not in LOG_LEVELS:
            raise ValueError(...)
```

`log_level` (F38) is the only argument with a default, so the existing
positional calls keep working. It is validated **once, at the boundary**,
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
`require_map_name`; `nav2` doesn't, so `bl dome_nav robot.launch.py --unit
nav2` works without inventing a map name. dome2 forwards `--map_name` to every
include, so in normal use the check only fires on a forgotten argument.

## Duck-typed `bl`

The functions take the shared `BetterLaunch` instance but **never import
better_launch**. They only call `bl.find`, `bl.include` and `bl.node`:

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
    bl.include(
        "nav2_bringup",
        "navigation_launch.py",
        params_file=params_file,
        use_sim_time=str(unit_args.sim_time).lower(),
        log_level=unit_args.log_level,
        use_composition="True",
        container_name=NAV2_CONTAINER,
    )
```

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

This is the leading candidate fix for I19, not a proven one; the live
measurement (TF42.4, TF42.5) decides whether it stays.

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

## Why the launch files stay separate

`robot.launch.py` and `remote.launch.py` look almost identical, which invites
merging them. They can't be: **better_launch reads launch arguments by parsing
each file's entry-function signature**, so every file needs its own literal
`@launch_this` function. The duplication is confined to those signatures;
everything with behavior lives here.

## Observations

1. **`EXPLORER_PARAMS` duplicates `robot_explore.launch.py`.** Intentional
   while that file is a known exception; it disappears when F36 TF36.5
   retires it.
2. **`nav2` is hard-wired to the explore config.** Nav mode needs
   `nav2_params_real.yaml`; F36 TF36.3 must choose between a config argument
   and a second unit once I13 lands.
3. **`map_persist_path` creates `$DOME_HOME` as a side effect.** Fine at
   launch time, but a pure path function plus an explicit `makedirs` in
   `start_slam` would read more honestly.
4. **Composition is unmeasured.** Whether one container lowers the Pi's
   discovery load enough is still open (F42); if it does not, the change is
   reverted.
5. **No guard against double starts.** Selecting `slam` on both machines
   starts two slam_toolboxes. Decided to leave this to the operator; worth a
   visible warning in the docs if it bites.
