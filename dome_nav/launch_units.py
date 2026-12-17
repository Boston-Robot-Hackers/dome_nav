#!/usr/bin/env python3
# launch_units — dome_nav's separately placeable launch units (F36)
# Author: Pito Salas and Claude Code
# Version: 14
# Created: 2026-11-23
# Updated: 2026-12-17
# Open Source Under MIT license
"""The nodes each dome_nav launch unit starts, shared by both launch files.

A *unit* is a group of nodes that is placed as one: on the robot, on the
remote computer, or either (spec: *Node placement*). `robot.launch.py` and
`remote.launch.py` each offer the units that can run on their side and call
the functions here, so the two files can't drift apart.

| Unit | Starts | Placement |
|------|--------|-----------|
| `slam` | slam_toolbox (upstream launch file) + slam_manager | either |
| `slam_localize` | slam_toolbox in localization mode on a saved map, which it never changes | robot |
| `nav2` | upstream `navigation_launch.py`, whole, in one container | robot only, for now |
| `explorer` | explorer_manager_node | either |
| `announcer` | event_announcer_node (speaks `/dome_nav/events`) | robot, next to speech_output |
| `depth_cloud` | depth_cloud_node (dome_vision's small depth image → points) | robot only |
| `floor_clutter` | floor_clutter_node (dome_vision's colour image → clutter points) | robot only |

`nav2` is robot-only because upstream `navigation_launch.py` also starts the
robot-only safety stop (`collision_monitor`); splitting it is deferred. It
uses the explore Nav2 config; `goals` "person" tightens its goal tolerance
(`merged_configs`).

The Nav2 servers run as components in one process (F42). As 11 processes
each had its own DDS participant, and their discovery traffic overloaded the
Pi (I19).

Two start-up faults shape how `slam` and `nav2` start:

- **Their upstream launch files run as `ros2 launch` processes** (I31).
  `bl.include` runs them in a fork of the launcher, which can freeze when it
  creates its first ROS node; Nav2's container then stays empty.
- **Their nodes don't use Fast DDS shared memory** (I36). With it, slam often
  heard no scans, and a Nav2 crash can leave it locked for every ROS program
  on the computer.

Each function takes the shared `BetterLaunch` instance (duck-typed: only
`find`, `node` and `process` are used), so this module imports no launch
framework and tests with a fake.
"""

import os
from dataclasses import dataclass

from dome_common.files import dome_home

from dome_nav.merged_configs import localize_params, person_goal_params

# ROS severities for the noisy upstream stacks (F38); dome_nav's own nodes stay
# at INFO, where only important events are logged.
LOG_LEVELS = ("debug", "info", "warn", "error", "fatal")

# Who sends Nav2 its goals: the explorer (any heading will do) or a person.
GOAL_SENDERS = ("explorer", "person")


@dataclass(frozen=True)
class UnitArgs:
    """The launch arguments a unit may need; each unit reads its own."""

    map_name: str
    sim_time: bool
    max_explore_radius: float
    blacklist_radius: float
    log_level: str = "warn"
    sim: bool = False
    explore_params: str = ""
    goals: str = "explorer"

    def __post_init__(self):
        if self.goals not in GOAL_SENDERS:
            raise ValueError(
                f"goals {self.goals!r} not one of {', '.join(GOAL_SENDERS)}"
            )
        if self.log_level not in LOG_LEVELS:
            raise ValueError(
                f"log_level {self.log_level!r} not one of {', '.join(LOG_LEVELS)}"
            )


# Real-robot explorer settings; several deliberately differ from the dataclass
# defaults (min_frontier_dist 0.5 vs 1.3, preferred_goal_distance 2.0 vs 1.0,
# min_frontier_size 10 vs 15, frontier_buffer_cells 0 vs 2, clearance_margin_m
# 0.20 vs 0.05, min_goal_dist_m 0.6 vs off: it must exceed xy_goal_tolerance
# 0.5, use_path_distance on vs off: a straight line sent goals behind walls).
# 0.0 = unlimited. Goals within about 0.2 m of a wall end in a
# collision-monitor hold on the robot, so its floor is 0.37 m; passages under
# 0.74 m wide then yield no goal inside them.
EXPLORER_PARAMS = {
    "max_frontier_dist": 0.0,
    "min_frontier_dist": 0.5,
    "min_goal_dist_m": 0.6,
    "preferred_goal_distance": 2.0,
    "frontier_buffer_cells": 0,
    "min_frontier_size": 10,
    "w_distance": 1.0,
    "w_novelty": 1.0,
    "w_clearance": 1.0,
    "robot_radius": 0.17,
    "clearance_margin_m": 0.20,
    "use_path_distance": True,
    "look_pass": False,
    "near_frontier_m": 0.5,
}

NAV2_EXPLORE_CONFIG = "nav2_params_explore_real.yaml"
NAV2_SIM_CONFIG = "nav2_params_explore_sim.yaml"
NAV2_CONTAINER = "nav2_container"
# The camera gives 10 depth images a second; Nav2 is sent every second result (I42).
DEPTH_PUBLISH_EVERY = 2

# Fast DDS over the network only; other nodes still reach these as before.
NO_SHARED_MEMORY = {"FASTDDS_BUILTIN_TRANSPORTS": "UDPv4"}

# dome_vision's small depth image and the cloud made from it (F37)
DEPTH_IMAGE_TOPIC = "/oak/depth_small"
DEPTH_CAMERA_INFO_TOPIC = "/oak/depth_small/camera_info"
DEPTH_POINTS_TOPIC = "/dome_nav/depth_points"
DEPTH_MARKS_TOPIC = "/dome_nav/depth_marks"

# dome_vision's colour image and the floor clutter found in it (F54)
COLOUR_IMAGE_TOPIC = "/oak/image/compressed"
COLOUR_CAMERA_INFO_TOPIC = "/oak/camera_info"
CLUTTER_MARKS_TOPIC = "/dome_nav/clutter_marks"
CLUTTER_CLEAR_TOPIC = "/dome_nav/clutter_clear"
CLUTTER_OVERLAY_TOPIC = "/dome_nav/clutter_overlay/compressed"
SLAM_CONFIG = "mapper_params_online_async.yaml"
SLAM_SIM_CONFIG = "mapper_params_online_async_sim.yaml"
EXPLORER_SIM_CONFIG = "explorer_sim.yaml"


def require_map_name(unit: str, unit_args: UnitArgs) -> None:
    if not unit_args.map_name:
        raise ValueError(f"unit {unit!r} needs --map_name <name>")


def map_persist_path(map_name: str) -> str:
    home = dome_home()
    os.makedirs(home, exist_ok=True)
    return os.path.join(home, "slam_maps", map_name)


def start_ros2_launch(bl, package: str, launch_file: str, **launch_args: str) -> None:
    """Run an upstream launch file as a `ros2 launch` process of its own."""
    arguments = [f"{name}:={value}" for name, value in launch_args.items()]
    bl.process(
        ["ros2", "launch", "--noninteractive", package, launch_file, *arguments],
        name=f"{package}_launch",
        env=NO_SHARED_MEMORY,
    )


def start_slam(bl, unit_args: UnitArgs) -> None:
    """slam_toolbox plus slam_manager, which saves and resumes the named map."""
    require_map_name("slam", unit_args)
    start_ros2_launch(
        bl,
        "slam_toolbox",
        "online_async_launch.py",
        slam_params_file=bl.find(
            "dome_nav", SLAM_SIM_CONFIG if unit_args.sim else SLAM_CONFIG
        ),
        use_sim_time=str(unit_args.sim_time).lower(),
    )
    bl.node(
        "dome_nav",
        "slam_manager_node",
        name="slam_manager",
        params={"map_persist_path": map_persist_path(unit_args.map_name)},
        env=NO_SHARED_MEMORY,
        use_sim_time=unit_args.sim_time,
        ros_waittime=30.0,
        lifecycle_waittime=None,
    )


def start_slam_localize(bl, unit_args: UnitArgs) -> None:
    """slam_toolbox finding the robot on the saved map `map_name`.

    The robot is taken to be at the map's (0, 0), until `/initialpose` (rviz's
    "2D Pose Estimate") says otherwise. There is no slam_manager: it would save
    over the map.
    """
    require_map_name("slam_localize", unit_args)
    slam_params_file = bl.find(
        "dome_nav", SLAM_SIM_CONFIG if unit_args.sim else SLAM_CONFIG
    )
    start_ros2_launch(
        bl,
        "slam_toolbox",
        "localization_launch.py",
        slam_params_file=localize_params(
            slam_params_file, map_persist_path(unit_args.map_name)
        ),
        use_sim_time=str(unit_args.sim_time).lower(),
    )


def start_nav2(bl, unit_args: UnitArgs) -> None:
    """Upstream Nav2 with the explore config (real or sim), in one process.

    The container gets the params file as upstream `bringup_launch.py` gives
    it; `navigation_launch.py` then loads the servers into it by name.
    """
    params_file = bl.find(
        "dome_nav", NAV2_SIM_CONFIG if unit_args.sim else NAV2_EXPLORE_CONFIG
    )
    if unit_args.goals == "person":
        params_file = person_goal_params(params_file)
    bl.node(
        "rclcpp_components",
        "component_container_isolated",
        name=NAV2_CONTAINER,
        param_files=params_file,
        env=NO_SHARED_MEMORY,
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


def start_explorer(bl, unit_args: UnitArgs) -> None:
    """The frontier explorer; idle until an ExploreArea goal arrives.

    Its tuning is EXPLORER_PARAMS on the robot, or a params file: the one
    named by `explore_params`, else the sim's when `sim` is set.
    """
    require_map_name("explorer", unit_args)
    tuning_file = unit_args.explore_params or (
        EXPLORER_SIM_CONFIG if unit_args.sim else ""
    )
    bl.node(
        "dome_nav",
        "explorer_manager_node",
        name="explore_manager",
        param_files=[bl.find("dome_nav", tuning_file)] if tuning_file else [],
        params={
            **({} if tuning_file else EXPLORER_PARAMS),
            "max_explore_radius": unit_args.max_explore_radius,
            "blacklist_radius": unit_args.blacklist_radius,
            "map_name": unit_args.map_name,
            "use_sim_time": unit_args.sim_time,
        },
        ros_waittime=30.0,
    )


def start_announcer(bl, unit_args: UnitArgs) -> None:
    """Speaks dome_nav's important events via dome_voice's speech_output (F38)."""
    bl.node(
        "dome_nav",
        "event_announcer_node",
        name="event_announcer",
        use_sim_time=unit_args.sim_time,
    )


def start_depth_cloud(bl, unit_args: UnitArgs) -> None:
    """Points from dome_vision's small depth image, for low obstacles (F37).

    Two clouds: every reading, which the costmap clears with, and the steady
    readings above the floor, which it marks with (`depth_cloud_node`).
    """
    bl.node(
        "dome_nav",
        "depth_cloud_node",
        name="depth_cloud",
        remaps={
            "image": DEPTH_IMAGE_TOPIC,
            "camera_info": DEPTH_CAMERA_INFO_TOPIC,
            "points": DEPTH_POINTS_TOPIC,
            "marks": DEPTH_MARKS_TOPIC,
        },
        params={"publish_every": DEPTH_PUBLISH_EVERY},
        use_sim_time=unit_args.sim_time,
    )


def start_floor_clutter(bl, unit_args: UnitArgs) -> None:
    """Clutter on the floor just ahead, from the colour image (F54)."""
    bl.node(
        "dome_nav",
        "floor_clutter_node",
        name="floor_clutter",
        remaps={
            "image": COLOUR_IMAGE_TOPIC,
            "camera_info": COLOUR_CAMERA_INFO_TOPIC,
            "marks": CLUTTER_MARKS_TOPIC,
            "clear": CLUTTER_CLEAR_TOPIC,
            "overlay/compressed": CLUTTER_OVERLAY_TOPIC,
        },
        use_sim_time=unit_args.sim_time,
    )


UNITS = {
    "slam": start_slam,
    "slam_localize": start_slam_localize,
    "nav2": start_nav2,
    "explorer": start_explorer,
    "announcer": start_announcer,
    "depth_cloud": start_depth_cloud,
    "floor_clutter": start_floor_clutter,
}


def start_unit(bl, unit: str, allowed: tuple[str, ...], unit_args: UnitArgs) -> None:
    """Start one unit, if this launch file offers it; otherwise raise."""
    if unit not in allowed:
        raise ValueError(f"unknown unit {unit!r}; valid units: {', '.join(allowed)}")
    UNITS[unit](bl, unit_args)
