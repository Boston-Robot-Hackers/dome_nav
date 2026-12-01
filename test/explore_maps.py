#!/usr/bin/env python3
# explore_maps.py — small occupancy grids shared by the F41 tests
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-11-30
# Updated: 2026-12-01
# Open Source Under MIT license

from dome_nav.explore_context import ExplorationContext, ExploreParams, MapInfo

UNKNOWN, FREE, WALL = -1, 0, 100


def room_map(size: int, resolution: float = 0.05) -> tuple[list[int], MapInfo]:
    """A walled room in unknown space, with doorways on two sides.

    The room spans cells 5..size-6; the left doorway (16 cells) is wider than
    the top one (12 cells), so the two frontiers differ in size and distance.
    """
    grid = [UNKNOWN] * (size * size)
    low, high = 5, size - 6
    for row in range(low, high + 1):
        for col in range(low, high + 1):
            is_wall = row in (low, high) or col in (low, high)
            grid[row * size + col] = WALL if is_wall else FREE
    middle = size // 2
    for row in range(middle - 8, middle + 8):
        grid[row * size + low] = FREE
    for col in range(middle - 2, middle + 10):
        grid[high * size + col] = FREE
    info = MapInfo(
        width=size, height=size, resolution=resolution, origin_x=0.0, origin_y=0.0
    )
    return grid, info


def room_ctx(size: int = 60, robot_xy=(2.4, 0.6)) -> ExplorationContext:
    grid, info = room_map(size)
    return ExplorationContext(
        map_data=grid,
        map_info=info,
        robot_xy=robot_xy,
        blacklist={(0.2, 0.2)},
        start_xy=(1.4, 1.4),
        params=ExploreParams(),
    )


def grid_from_rows(rows: list[str], resolution: float = 1.0):
    """Build a map from text rows: '#' wall, '.' free, '?' unknown."""
    cell_values = {"#": WALL, ".": FREE, "?": UNKNOWN}
    grid = [cell_values[char] for row in rows for char in row]
    info = MapInfo(
        width=len(rows[0]),
        height=len(rows),
        resolution=resolution,
        origin_x=0.0,
        origin_y=0.0,
    )
    return grid, info


# Two rooms split by a wall at column 5, joined by a doorway in the bottom row.
# Frontier A (row 1, col 6) is 2 m from the robot in a straight line but about
# 13 m by path; frontier B (row 5, col 1) is 5 m away either way.
TWO_ROOM_ROWS = [
    "######?#####",
    "#....#.....#",
    "#....#.....#",
    "#....#.....#",
    "#....#.....#",
    "?....#.....#",
    "#....#.....#",
    "#..........#",
    "############",
]
TWO_ROOM_ROBOT_XY = (4.5, 1.5)
FRONTIER_A_XY = (6.5, 1.5)
FRONTIER_B_XY = (1.5, 5.5)


def two_room_ctx(is_door_open: bool = True, has_frontier_b: bool = True):
    rows = list(TWO_ROOM_ROWS)
    if not is_door_open:
        rows[7] = "#....#.....#"
    if not has_frontier_b:
        rows[5] = "#....#.....#"
    grid, info = grid_from_rows(rows)
    return ExplorationContext(
        map_data=grid,
        map_info=info,
        robot_xy=TWO_ROOM_ROBOT_XY,
        blacklist=set(),
        start_xy=None,
        params=ExploreParams(),
    )
