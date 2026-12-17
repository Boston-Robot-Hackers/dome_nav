#!/usr/bin/env python3
# costmap_diagnostics.py — Nav2 costmap reads and the nav-failure dump (ROS side)
# Author: Pito Salas and Claude Code
# Version: 4
# Created: 2026-11-26
# Updated: 2026-12-17
# Open Source Under MIT license

import math

from nav_msgs.msg import OccupancyGrid

XY = tuple[float, float]
SEP = "=" * 60
# The CLI way to start exploring (notes.md, *Exploration control*); dome_nav has
# no /intent, so the ExploreArea action is the only entry point.
EXPLORE_RESTART_COMMAND = (
    "ros2 action send_goal --feedback /explore_area "
    "dome_nav_msgs/action/ExploreArea \"{map_name: ''}\""
)

# /global_costmap/costmap and /local_costmap/costmap are nav_msgs/OccupancyGrid:
# Nav2 scales the raw 0-255 costmap onto this topic (lethal 254->100,
# inscribed 253->99, unknown 255->-1). All cost reads here are on that scaled grid.
LETHAL_COST = 100
INSCRIBED_COST = 99
# A goal on a lethal or inscribed cell puts the footprint in guaranteed collision,
# so the planner rejects it — treat both as "do not send".
LETHAL_THRESHOLD = INSCRIBED_COST

# ComputePathToPose error codes (200 range), FollowPath error codes (100 range).
NAV2_ERROR_CODES = {
    0: "NONE",
    100: "FOLLOW/UNKNOWN",
    101: "FOLLOW/INVALID_CONTROLLER",
    102: "FOLLOW/TF_ERROR",
    103: "FOLLOW/INVALID_PATH",
    104: "FOLLOW/PATIENCE_EXCEEDED",
    105: "FOLLOW/FAILED_TO_MAKE_PROGRESS",
    106: "FOLLOW/NO_VALID_CONTROL",
    107: "FOLLOW/CONTROLLER_TIMED_OUT",
    200: "PLAN/UNKNOWN",
    201: "PLAN/INVALID_PLANNER",
    202: "PLAN/TF_ERROR",
    203: "PLAN/START_OUTSIDE_MAP",
    204: "PLAN/GOAL_OUTSIDE_MAP",
    205: "PLAN/START_OCCUPIED",
    206: "PLAN/GOAL_OCCUPIED",
    207: "PLAN/TIMEOUT",
    208: "PLAN/NO_VALID_PATH",
}


def col_row_of(costmap: OccupancyGrid, xy: XY) -> tuple[int, int]:
    """The cell holding `xy`. Floored: int() would put a point just outside the
    left or bottom edge in cell 0."""
    info = costmap.info
    return (
        math.floor((xy[0] - info.origin.position.x) / info.resolution),
        math.floor((xy[1] - info.origin.position.y) / info.resolution),
    )


def costmap_cell_cost(costmap: OccupancyGrid | None, xy: XY) -> int | None:
    if costmap is None:
        return None
    info = costmap.info
    col, row = col_row_of(costmap, xy)
    if col < 0 or col >= info.width or row < 0 or row >= info.height:
        return None
    return costmap.data[row * info.width + col]


def costmap_radius_costs(
    costmap: OccupancyGrid | None, xy: XY, radius_cells: int = 4
) -> str:
    if costmap is None:
        return "n/a"
    info = costmap.info
    cx, cy = col_row_of(costmap, xy)
    costs = []
    for dr in range(-radius_cells, radius_cells + 1):
        row = []
        for dc in range(-radius_cells, radius_cells + 1):
            col, grid_row = cx + dc, cy + dr
            if not (0 <= col < info.width and 0 <= grid_row < info.height):
                row.append("    ")
                continue
            cost = costmap.data[grid_row * info.width + col]
            if cost >= LETHAL_COST:
                row.append("XXX")
            elif cost < 0:
                row.append("???")
            elif dc == 0 and dr == 0:
                row.append(f"[{cost:3d}]")
            else:
                row.append(f"{cost:4d}")
        costs.append(" ".join(row))
    return "\n      ".join(costs)


def format_failure_diagnostics(
    goal_xy: XY,
    robot_xy: XY | None,
    status: str,
    elapsed: float,
    goal_count: int,
    global_costmap: OccupancyGrid | None,
    local_costmap: OccupancyGrid | None,
    blacklist: set[XY],
    nav2_error_code: int = 0,
    nav2_error_msg: str = "",
    algorithm_report: str | None = None,
) -> str:
    """Render the node-general nav-failure dump as a multi-line string.

    Anything algorithm-specific (e.g. frontier clusters) arrives pre-rendered in
    algorithm_report and is appended blindly.
    """
    error_name = NAV2_ERROR_CODES.get(nav2_error_code, f"code={nav2_error_code}")
    lines = [
        SEP,
        f"NAV FAILURE: goal #{goal_count}  status={status}  elapsed={elapsed}s",
        (
            f"  nav2 error: {error_name}  ({nav2_error_msg})"
            if nav2_error_msg
            else f"  nav2 error: {error_name}"
        ),
        f"  goal_xy  : ({goal_xy[0]:.3f}, {goal_xy[1]:.3f})",
    ]
    if robot_xy:
        dist = math.sqrt(
            (goal_xy[0] - robot_xy[0]) ** 2 + (goal_xy[1] - robot_xy[1]) ** 2
        )
        lines.append(
            f"  robot_xy : ({robot_xy[0]:.3f}, {robot_xy[1]:.3f})  dist={dist:.2f}m"
        )
    else:
        lines.append("  robot_xy : unavailable")

    for label, cm in (("global", global_costmap), ("local", local_costmap)):
        lines.extend(failure_costmap_lines(label, cm, goal_xy, robot_xy))

    lines.append(f"  blacklist: {len(blacklist)} entries")
    if blacklist:
        entries = "  ".join(f"({x:.2f},{y:.2f})" for x, y in sorted(blacklist))
        lines.append(f"    {entries}")

    if algorithm_report:
        lines.append(algorithm_report)

    lines.append(SEP)
    lines.append(
        "Exploration goes on with the next goal. To start a new run after "
        f"this one ends: {EXPLORE_RESTART_COMMAND}"
    )
    lines.append(SEP)
    return "\n".join(lines)


def failure_costmap_lines(
    label: str, cm: OccupancyGrid | None, goal_xy: XY, robot_xy: XY | None
) -> list[str]:
    gc = costmap_cell_cost(cm, goal_xy)
    rc = costmap_cell_cost(cm, robot_xy) if robot_xy else None
    lines = [
        (
            f"  {label:6s} costmap @ goal={gc!s:>4}  @ robot={rc!s:>4}"
            f"  (lethal={LETHAL_COST} inscribed={INSCRIBED_COST} unknown=-1)"
        ),
        f"  {label:6s} costmap 4-cell radius around GOAL (XXX=lethal ???=unknown):",
        f"      {costmap_radius_costs(cm, goal_xy, 4)}",
    ]
    if robot_xy:
        lines.append(f"  {label:6s} costmap 4-cell radius around ROBOT:")
        lines.append(f"      {costmap_radius_costs(cm, robot_xy, 4)}")
    return lines
