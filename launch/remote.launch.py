#!/usr/bin/env python3
# remote.launch.py — dome_nav on the remote computer: one launch unit per include
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-23
# Updated: 2026-11-23
# Open Source Under MIT license
#
# Usage:
#   bl dome_nav remote.launch.py --unit explorer --map_name <name>
#   bl dome_nav remote.launch.py --unit slam --map_name <name>
#   bl dome2 remote.launch.py --options "explorer" --map_name <name>
"""Start one of dome_nav's remote-capable launch units (F36).

The remote counterpart of `robot.launch.py`: it offers every unit that can run
off the robot, `slam` and `explorer`. `nav2` is not offered: it includes the
robot-only safety stop until Nav2 is split. Selecting the same unit here and
on the robot starts it twice; that is the operator's call (stack launch
conventions, *Placement*).
"""

from better_launch import BetterLaunch, launch_this

from dome_nav.launch_units import UnitArgs, start_unit

REMOTE_UNITS = ("slam", "explorer")


@launch_this(ui=True)
def remote_launch(
    unit: str = "explorer",
    map_name: str = "",
    sim_time: bool = False,
    max_explore_radius: float = 0.0,
    blacklist_radius: float = 0.5,
):
    """Start one remote-side unit.

    Parameters
    ----------
    unit : str
        The unit to start: "slam" or "explorer".
    map_name : str
        Name of the map slam_manager saves and reloads, and the explorer
        records. Required by both units.
    sim_time : bool
        Use simulated time (/clock) instead of the wall clock.
    max_explore_radius : float
        Explorer only: limit exploration to this radius (m) from the start
        pose. 0.0 means unlimited.
    blacklist_radius : float
        Explorer only: radius (m) around a failed goal to exclude.
    """
    start_unit(
        BetterLaunch(),
        unit,
        REMOTE_UNITS,
        UnitArgs(map_name, sim_time, max_explore_radius, blacklist_radius),
    )
