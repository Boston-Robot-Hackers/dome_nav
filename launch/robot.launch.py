#!/usr/bin/env python3
# robot.launch.py — dome_nav on the physical robot: one launch unit per include
# Author: Pito Salas and Claude Code
# Version: 3
# Created: 2026-11-17
# Updated: 2026-11-24
# Open Source Under MIT license
#
# Usage:
#   bl dome_nav robot.launch.py --map_name <name>                  # slam unit
#   bl dome_nav robot.launch.py --unit nav2                        # Nav2 only
#   bl dome_nav robot.launch.py --unit explorer --map_name <name>  # explorer only
#   bl dome2 robot.launch.py --options "d sl nav2 explorer" --map_name <name>
"""Start one of dome_nav's robot-capable launch units (F36).

A unit is a group of nodes placed as one; see `dome_nav.launch_units`. This
file offers every unit that can run on the robot: `slam`, `nav2` and
`explorer`. Modes are combinations of units chosen in dome2, e.g. explore =
`sl nav2 explorer`. dome2 selects each unit with a per-entry `unit` argument.

`nav2` is robot-only for now (it includes the safety stop) and uses the
explore config. The `localization` unit and nav mode return after dome_nav
I13, which reworks the real-robot params for Kilted.

Known problem: on Kilted, slam_toolbox sometimes stays `inactive` because its
configure reply is lost at startup (I13). Check with
`ros2 lifecycle get /slam_toolbox`.
"""

from better_launch import BetterLaunch, launch_this

from dome_nav.launch_units import UnitArgs, start_unit

ROBOT_UNITS = ("slam", "nav2", "explorer", "announcer")


@launch_this(ui=True)
def robot_launch(
    unit: str = "slam",
    map_name: str = "",
    sim_time: bool = False,
    max_explore_radius: float = 0.0,
    blacklist_radius: float = 0.5,
    log_level: str = "warn",
):
    """Start one robot-side unit.

    Parameters
    ----------
    unit : str
        The unit to start: "slam", "nav2", "explorer" or "announcer".
    map_name : str
        Name of the map slam_manager saves and reloads, and the explorer
        records. Required by "slam" and "explorer".
    sim_time : bool
        Use simulated time (/clock) instead of the wall clock.
    max_explore_radius : float
        Explorer only: limit exploration to this radius (m) from the start
        pose. 0.0 means unlimited.
    blacklist_radius : float
        Explorer only: radius (m) around a failed goal to exclude.
    log_level : str
        nav2 only: ROS log level for the Nav2 nodes ("debug", "info", "warn",
        "error", "fatal"). Default "warn" keeps the log to dome_nav's events;
        use "info" or "debug" when debugging Nav2.
    """
    start_unit(
        BetterLaunch(),
        unit,
        ROBOT_UNITS,
        UnitArgs(map_name, sim_time, max_explore_radius, blacklist_radius, log_level),
    )
