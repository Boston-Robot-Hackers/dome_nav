#!/usr/bin/env python3
# launch_units — dome_nav's separately placeable launch units (F36)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-23
# Updated: 2026-11-23
# Open Source Under MIT license
"""The nodes each dome_nav launch unit starts, shared by both launch files.

A *unit* is a group of nodes that is placed as one: on the robot, on the
remote computer, or either (spec: *Node placement*). `robot.launch.py` and
`remote.launch.py` each offer the units that can run on their side and call
the functions here, so the two files can't drift apart.

| Unit | Starts | Placement |
|------|--------|-----------|
| `slam` | slam_toolbox (upstream include) + slam_manager | either |
| `nav2` | upstream `navigation_launch.py`, whole | robot only, for now |
| `explorer` | explorer_manager_node | either |

`nav2` is robot-only because upstream `navigation_launch.py` also starts the
robot-only safety stop (`collision_monitor`); splitting it is deferred. It
uses the explore Nav2 config; nav mode's config comes with I13.

Each function takes the shared `BetterLaunch` instance (duck-typed: only
`find`, `include` and `node` are used), so this module imports no launch
framework and tests with a fake.
"""

import os
from dataclasses import dataclass

from dome_nav.utils import dome_home


@dataclass(frozen=True)
class UnitArgs:
    """The launch arguments a unit may need; each unit reads its own."""

    map_name: str
    sim_time: bool
    max_explore_radius: float
    blacklist_radius: float


# Real-robot explorer settings; several deliberately differ from the dataclass
# defaults (min_frontier_dist 0.5 vs 1.3, preferred_goal_distance 2.0 vs 1.0,
# min_frontier_size 10 vs 15, frontier_buffer_cells 0 vs 2). 0.0 = unlimited.
EXPLORER_PARAMS = {
    "max_frontier_dist": 0.0,
    "min_frontier_dist": 0.5,
    "preferred_goal_distance": 2.0,
    "frontier_buffer_cells": 0,
    "min_frontier_size": 10,
    "w_distance": 1.0,
    "w_novelty": 1.0,
    "w_clearance": 1.0,
    "robot_radius": 0.17,
    "clearance_margin_m": 0.05,
}

NAV2_EXPLORE_CONFIG = "nav2_params_explore_real.yaml"
SLAM_CONFIG = "mapper_params_online_async.yaml"


def require_map_name(unit: str, unit_args: UnitArgs) -> None:
    if not unit_args.map_name:
        raise ValueError(f"unit {unit!r} needs --map_name <name>")


def map_persist_path(map_name: str) -> str:
    home = dome_home()
    os.makedirs(home, exist_ok=True)
    return os.path.join(home, "slam_maps", map_name)


def start_slam(bl, unit_args: UnitArgs) -> None:
    """slam_toolbox plus slam_manager, which saves and resumes the named map."""
    require_map_name("slam", unit_args)
    bl.include(
        "slam_toolbox",
        "online_async_launch.py",
        slam_params_file=bl.find("dome_nav", SLAM_CONFIG),
        use_sim_time=str(unit_args.sim_time).lower(),
    )
    bl.node(
        "dome_nav",
        "slam_manager_node",
        name="slam_manager",
        params={"map_persist_path": map_persist_path(unit_args.map_name)},
        use_sim_time=unit_args.sim_time,
        ros_waittime=30.0,
        lifecycle_waittime=None,
    )


def start_nav2(bl, unit_args: UnitArgs) -> None:
    """Upstream Nav2 navigation stack with the explore config."""
    bl.include(
        "nav2_bringup",
        "navigation_launch.py",
        params_file=bl.find("dome_nav", NAV2_EXPLORE_CONFIG),
        use_sim_time=str(unit_args.sim_time).lower(),
    )


def start_explorer(bl, unit_args: UnitArgs) -> None:
    """The frontier explorer; idle until an ExploreArea goal arrives."""
    require_map_name("explorer", unit_args)
    bl.node(
        "dome_nav",
        "explorer_manager_node",
        name="explore_manager",
        params={
            **EXPLORER_PARAMS,
            "max_explore_radius": unit_args.max_explore_radius,
            "blacklist_radius": unit_args.blacklist_radius,
            "map_name": unit_args.map_name,
            "use_sim_time": unit_args.sim_time,
        },
        ros_waittime=30.0,
    )


UNITS = {
    "slam": start_slam,
    "nav2": start_nav2,
    "explorer": start_explorer,
}


def start_unit(bl, unit: str, allowed: tuple[str, ...], unit_args: UnitArgs) -> None:
    """Start one unit, if this launch file offers it; otherwise raise."""
    if unit not in allowed:
        raise ValueError(f"unknown unit {unit!r}; valid units: {', '.join(allowed)}")
    UNITS[unit](bl, unit_args)
