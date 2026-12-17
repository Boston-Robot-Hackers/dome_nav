#!/usr/bin/env python3
# robot_explore.launch.py — SLAM + Nav2 stack + frontier exploration for autonomous
# map building
# Author: Pito Salas and Claude Code
# Version: 5
# Created: 2026-11-23
# Updated: 2026-12-17
# Open Source Under MIT license

import os

from ament_index_python.packages import get_package_share_directory
from better_launch import BetterLaunch, launch_this
from dome_common.files import dome_home

from dome_nav.launch_units import EXPLORER_PARAMS


@launch_this(ui=True)
def robot_explore_launch(
    use_sim_time: str = "false",
    map_name: str = "",
    max_explore_radius: float = 0.0,
    blacklist_radius: float = 0.5,
):
    if not map_name:
        raise ValueError(
            "map_name is required: bl robot_explore.launch.py --map_name <name>"
        )

    bl = BetterLaunch()

    home = dome_home()
    slam_map_path = os.path.join(home, "slam_maps", map_name)
    os.makedirs(home, exist_ok=True)

    pkg = get_package_share_directory("dome_nav")

    slam_config = os.path.join(pkg, "config", "mapper_params_online_async.yaml")

    # Full standalone config, loaded verbatim -- no patch chain.
    nav2_config = os.path.join(pkg, "config", "nav2_params_explore_real.yaml")

    bl.include(
        "slam_toolbox",
        "online_async_launch.py",
        slam_params_file=slam_config,
        use_sim_time=use_sim_time,
    )

    bl.include(
        "nav2_bringup",
        "navigation_launch.py",
        params_file=nav2_config,
        use_sim_time=use_sim_time,
    )

    bl.node(
        "dome_nav",
        "slam_manager_node",
        name="slam_manager",
        params={"map_persist_path": slam_map_path},
        ros_waittime=30.0,
        lifecycle_waittime=None,
    )

    # The explorer unit's own settings, so missions pick goals as `dm explore` does.
    bl.node(
        "dome_nav",
        "explorer_manager_node",
        name="explore_manager",
        params={
            **EXPLORER_PARAMS,
            "max_explore_radius": max_explore_radius,
            "blacklist_radius": blacklist_radius,
            "map_name": map_name,
            "use_sim_time": use_sim_time == "true",
        },
        ros_waittime=30.0,
    )
