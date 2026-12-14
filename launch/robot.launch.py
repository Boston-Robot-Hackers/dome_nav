#!/usr/bin/env python3
# robot.launch.py — dome_nav on the physical robot: one launch unit per include
# Author: Pito Salas and Claude Code
# Version: 7
# Created: 2026-11-17
# Updated: 2026-12-14
# Open Source Under MIT license
#
# Usage:
#   bl dome_nav robot.launch.py --map_name <name>                  # slam unit
#   bl dome_nav robot.launch.py --unit slam_localize --map_name <name>  # find the robot on a saved map
#   bl dome_nav robot.launch.py --unit nav2                        # Nav2 only
#   bl dome_nav robot.launch.py --unit nav2 --goals person         # Nav2 for goals set in rviz2
#   bl dome_nav robot.launch.py --unit explorer --map_name <name>  # explorer only
#   bl dome_nav robot.launch.py --unit depth_cloud                 # depth points (needs dome_vision)
#   bl dome_nav robot.launch.py --unit floor_clutter               # floor clutter (needs dome_vision)
#   bl dome2 explore.launch.py --map_name <name>                   # slam, nav2, explorer
"""Start one of dome_nav's robot-capable launch units (F36).

A unit is a group of nodes placed as one; see `dome_nav.launch_units`. This
file offers every unit that can run on the robot: `slam`, `slam_localize`,
`nav2`, `explorer`, `announcer`, `depth_cloud` and `floor_clutter`. Modes are
combinations of units chosen in dome2, e.g. its `explore.launch.py` includes
this file once per unit, with `unit=`.

`nav2` is robot-only for now (it includes the safety stop) and uses the
explore config, with a tighter goal tolerance when `goals` is "person".
`slam_localize` takes the place of `slam` for driving on a saved map.

Known problem: on Kilted, slam_toolbox sometimes stays `inactive` because its
configure reply is lost at startup (I13). Check with
`ros2 lifecycle get /slam_toolbox`.
"""

from better_launch import BetterLaunch, launch_this

from dome_nav.launch_units import UnitArgs, start_unit

ROBOT_UNITS = (
    "slam",
    "slam_localize",
    "nav2",
    "explorer",
    "announcer",
    "depth_cloud",
    "floor_clutter",
)


@launch_this(ui=True)
def robot_launch(
    unit: str = "slam",
    map_name: str = "",
    sim_time: bool = False,
    max_explore_radius: float = 0.0,
    blacklist_radius: float = 0.5,
    log_level: str = "warn",
    sim: bool = False,
    explore_params: str = "",
    goals: str = "explorer",
):
    """Start one robot-side unit.

    Parameters
    ----------
    unit : str
        The unit to start: "slam", "slam_localize", "nav2", "explorer",
        "announcer", "depth_cloud" or "floor_clutter".
    map_name : str
        Name of the map slam_manager saves and reloads, and the explorer
        records. Required by "slam" and "explorer". For "slam_localize", the
        saved map to find the robot on.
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
    sim : bool
        Use the Gazebo sim's params for slam, Nav2 and the explorer
        (dome2's vm_sim.launch.py sets it). Separate from sim_time, which
        is only the clock: a bag replay uses sim time with real params.
    explore_params : str
        Explorer only: a params file in dome_nav's config/ to tune it with,
        in place of the built-in tuning, e.g. explorer_sim.yaml. Comparing
        two tunings means two runs with two files.
    goals : str
        nav2 only: who sends the goals. "explorer" (default) reaches a goal
        within 0.5 m at any heading; "person" needs the spot within 0.25 m
        and the heading within 0.25 rad (14 degrees).
    """
    start_unit(
        BetterLaunch(),
        unit,
        ROBOT_UNITS,
        UnitArgs(
            map_name,
            sim_time,
            max_explore_radius,
            blacklist_radius,
            log_level,
            sim,
            explore_params,
            goals,
        ),
    )
