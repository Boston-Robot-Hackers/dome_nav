#!/usr/bin/env python3
# merged_configs — params files made from a tuned config plus a few changes
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-12-14
# Updated: 2026-12-14
# Open Source Under MIT license
"""Params files for driving to a person's goals on a saved map (dome2 F21).

Both the Nav2 and the slam config are tuned for exploring. Here each gets the
few values that must differ, in a merged copy under DOME_HOME's launch cache,
so there is no second tuned file to keep in step.

- **`person_goal_params`:** a person picks a spot and a heading, so both count.
  The explore config accepts any heading within 0.5 m, which suits a frontier.
- **`localize_params`:** slam_toolbox finds the robot on a saved map without
  changing it. It starts at the map's origin: where odometry was zero, usually
  the last base start, and not where mapping began. Its localization mode refuses
  `map_start_at_dock`, so the pose is given instead.
"""

import os

import yaml

from dome_nav.utils import write_config

PERSON_GOAL_TOLERANCE = {"xy_goal_tolerance": 0.25, "yaw_goal_tolerance": 0.25}
MAP_ORIGIN_POSE = [0.0, 0.0, 0.0]
POSE_GRAPH_SUFFIXES = (".posegraph", ".data")


def read_yaml(path: str) -> dict:
    with open(path) as params_file:
        return yaml.safe_load(params_file)


def person_goal_params(nav2_params_file: str) -> str:
    """Path of a copy of the Nav2 params that needs the goal's spot and heading."""
    config = read_yaml(nav2_params_file)
    controller = config["controller_server"]["ros__parameters"]
    controller["general_goal_checker"].update(PERSON_GOAL_TOLERANCE)
    return write_config(config)


def localize_params(slam_params_file: str, map_path: str) -> str:
    """Path of a copy of the slam params that localizes on the saved map.

    `map_path` is the map's path without a suffix, as slam_toolbox takes it.
    """
    for suffix in POSE_GRAPH_SUFFIXES:
        if not os.path.exists(map_path + suffix):
            raise FileNotFoundError(f"no saved map: {map_path + suffix} is missing")
    config = read_yaml(slam_params_file)
    slam = config["slam_toolbox"]["ros__parameters"]
    slam.update(
        mode="localization",
        map_file_name=map_path,
        map_start_pose=MAP_ORIGIN_POSE,
        map_start_at_dock=False,
    )
    return write_config(config)
