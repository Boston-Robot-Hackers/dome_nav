#!/usr/bin/env python3
# look_points.py — where to stand to look into an opening the robot cannot enter (F47)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-07
# Updated: 2026-12-07
# Open Source Under MIT license
"""Look points: safe places from which the lidar can see a frontier edge.

A frontier edge can be *settled*: every goal near it is under the clearance
floor, no path reaches it, or it is too small. The explorer never sends the
robot there, so an opening seen only from afar is never looked into. A look
point is a place to stand and scan from instead of a place to pass through.

A cell qualifies when it is free, has a path from the robot, is at least the
clearance floor from any occupied cell, lies within `max_look_dist_m` of the
edge, and has a clear straight line through known free cells to at least
`min_seen_fraction` of the edge's cells. The qualifying cell nearest the edge
wins. Candidates are tried nearest-first, so the costly line-of-sight check
runs only until the first one passes.

The lidar sees all round, so a look point has no heading.
"""

import math
from collections.abc import Sequence
from dataclasses import dataclass

from dome_nav.frontier_explorer import bresenham_cells, cell_to_world
from dome_nav.path_distance import MapInfo, PathField

FREE = 0


@dataclass(frozen=True)
class LookRules:
    """The rules agreed on the f11b and f11d maps (TF47.0)."""

    min_edge_cells: int = 5
    max_look_dist_m: float = 3.0
    min_seen_fraction: float = 0.5


@dataclass(frozen=True)
class LookGrid:
    """One tick's map and the fields computed from it, shared by every edge."""

    map_data: Sequence[int]
    map_info: MapInfo
    clearance_cells: Sequence[float]
    path_field: PathField
    floor_m: float  # robot_radius + clearance_margin_m


@dataclass(frozen=True)
class LookPoint:
    cell_index: int
    world_xy: tuple[float, float]
    dist_to_edge_m: float
    seen_cells: int


def has_line_of_sight(grid: LookGrid, from_index: int, to_index: int) -> bool:
    """True when every cell on the line, the target included, is known free."""
    width = grid.map_info.width
    from_row, from_col = divmod(from_index, width)
    to_row, to_col = divmod(to_index, width)
    for row, col in bresenham_cells(from_row, from_col, to_row, to_col):
        if grid.map_data[row * width + col] != FREE:
            return False
    return True


def count_seen(grid: LookGrid, from_index: int, edge: Sequence[int]) -> int:
    return sum(has_line_of_sight(grid, from_index, cell) for cell in edge)


def sees_edge(
    grid: LookGrid, from_index: int, edge: Sequence[int], rules: LookRules
) -> bool:
    """True when a look from from_index sees enough of edge to count as looked at."""
    return count_seen(grid, from_index, edge) >= rules.min_seen_fraction * len(edge)


def candidate_cells(
    grid: LookGrid, edge: Sequence[int], rules: LookRules
) -> list[tuple[float, int]]:
    """(distance to the edge in m, cell index) for every qualifying cell, nearest first.

    Searches the square of side 2 * max_look_dist_m around the edge's bounding box.
    """
    info = grid.map_info
    edge_cells = [divmod(cell, info.width) for cell in edge]
    reach = math.ceil(rules.max_look_dist_m / info.resolution)
    floor_cells = grid.floor_m / info.resolution
    rows = [row for row, _ in edge_cells]
    cols = [col for _, col in edge_cells]
    candidates = []
    for row in range(
        max(0, min(rows) - reach), min(info.height, max(rows) + reach + 1)
    ):
        for col in range(
            max(0, min(cols) - reach), min(info.width, max(cols) + reach + 1)
        ):
            index = row * info.width + col
            if (
                grid.map_data[index] != FREE
                or grid.clearance_cells[index] < floor_cells
            ):
                continue
            if grid.path_field.length_m(index) is None:
                continue
            dist_m = info.resolution * min(
                math.hypot(row - edge_row, col - edge_col)
                for edge_row, edge_col in edge_cells
            )
            if dist_m <= rules.max_look_dist_m:
                candidates.append((dist_m, index))
    candidates.sort()
    return candidates


def find_look_point(
    grid: LookGrid, edge: Sequence[int], rules: LookRules
) -> LookPoint | None:
    """The nearest qualifying cell from which the edge is seen, or None.

    edge is a frontier cluster: flat cell indices into grid.map_data. Edges under
    rules.min_edge_cells get no look point.
    """
    if len(edge) < rules.min_edge_cells:
        return None
    for dist_m, index in candidate_cells(grid, edge, rules):
        seen = count_seen(grid, index, edge)
        if seen >= rules.min_seen_fraction * len(edge):
            return LookPoint(index, cell_to_world(index, grid.map_info), dist_m, seen)
    return None
