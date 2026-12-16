#!/usr/bin/env python3
# path_distance.py — drivable path length over the occupancy grid (F30)
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-12-01
# Updated: 2026-12-15
# Open Source Under MIT license
"""Path length from the robot to every cell it can drive to, on the SLAM map.

One Dijkstra pass per goal decision. A cell is *passable* when it is free and at
least the robot's radius from the nearest occupied cell, so a gap narrower than
the robot is not crossed. Unknown and occupied cells are impassable. Steps are
8-connected; a diagonal step is refused when either cell it cuts between is
occupied, so a path never squeezes past a wall corner. Unknown side cells do not
refuse it: free space seen along sparse lidar rays is a lattice of thin diagonal
streaks, and it must stay connected.

The grid is padded with one impassable ring, which lets the pass use fixed
neighbour offsets with no bounds checks. PathField hides the padding: callers
pass and receive ordinary flat cell indices.

When the robot's own cell is not passable (the map puts it against a wall), the
pass starts from the nearest passable cell within SNAP_RADIUS_M and counts the
snap distance. With no such cell there is no field, and the caller falls back to
straight-line distance for that decision.
"""

import heapq
import math
from collections.abc import Sequence
from dataclasses import dataclass

from dome_nav.explore_context import MapInfo

# /map (SLAM OccupancyGrid) convention: -1 unknown, 0 free, 100 occupied. Cells at
# or above this are walls.
OCCUPIED_THRESHOLD = 65
SQRT2 = math.sqrt(2.0)
SNAP_RADIUS_M = 0.3
UNREACHED = float("inf")


@dataclass
class PathField:
    """Path length and previous cell for every cell, on the padded grid."""

    dist_cells: list[float]  # UNREACHED where no path exists
    parent: list[int]  # padded index of the previous cell; -1 at the start
    map_info: MapInfo

    def padded_index(self, cell_index: int) -> int:
        row, col = divmod(cell_index, self.map_info.width)
        return (row + 1) * (self.map_info.width + 2) + col + 1

    def cell_index(self, padded_index: int) -> int:
        row, col = divmod(padded_index, self.map_info.width + 2)
        return (row - 1) * self.map_info.width + col - 1

    def length_m(self, cell_index: int) -> float | None:
        """Path length from the robot to the cell, or None when none exists."""
        dist_cells = self.dist_cells[self.padded_index(cell_index)]
        if dist_cells == UNREACHED:
            return None
        return dist_cells * self.map_info.resolution

    def is_near_reached(self, cell: tuple[int, int], radius_m: float) -> bool:
        """True when a path reaches some cell within radius_m of (row, col) cell.

        cell may lie outside the map, whose bounds change as it grows.
        """
        row, col = cell
        radius_cells = radius_m / self.map_info.resolution
        reach = math.floor(radius_cells)
        return any(
            self.length_m(near_row * self.map_info.width + near_col) is not None
            for near_row in range(
                max(0, row - reach), min(self.map_info.height, row + reach + 1)
            )
            for near_col in range(
                max(0, col - reach), min(self.map_info.width, col + reach + 1)
            )
            if math.hypot(near_row - row, near_col - col) <= radius_cells
        )

    def goal_cell(self, cell_index: int, inset_m: float) -> int:
        """The path cell inset_m back from a reached cell, toward the robot.

        Returns the cell itself when its whole path is shorter than inset_m.
        """
        target = self.padded_index(cell_index)
        if self.dist_cells[target] == UNREACHED:
            raise ValueError(f"no path to cell {cell_index}")
        inset_cells = inset_m / self.map_info.resolution
        if self.dist_cells[target] < inset_cells:
            return cell_index
        current = target
        is_short = True
        while is_short and self.parent[current] != -1:
            current = self.parent[current]
            is_short = self.dist_cells[target] - self.dist_cells[current] < inset_cells
        return self.cell_index(current)


def padded_passable(
    map_data: Sequence[int],
    map_info: MapInfo,
    clearance_cells: Sequence[float],
    min_clearance_cells: float,
) -> bytearray:
    """1 for each free cell with enough clearance, inside a ring of 0."""
    width = map_info.width
    stride = width + 2
    passable = bytearray(stride * (map_info.height + 2))
    for row in range(map_info.height):
        row_start = row * width
        padded_start = (row + 1) * stride + 1
        for col in range(width):
            cell = row_start + col
            if map_data[cell] == 0 and clearance_cells[cell] >= min_clearance_cells:
                passable[padded_start + col] = 1
    return passable


def padded_unoccupied(map_data: Sequence[int], map_info: MapInfo) -> bytearray:
    """1 for each free or unknown cell, inside a ring of 0."""
    width = map_info.width
    stride = width + 2
    unoccupied = bytearray(stride * (map_info.height + 2))
    for row in range(map_info.height):
        row_start = row * width
        padded_start = (row + 1) * stride + 1
        for col in range(width):
            if map_data[row_start + col] < OCCUPIED_THRESHOLD:
                unoccupied[padded_start + col] = 1
    return unoccupied


def snapped_start(
    passable: bytearray, map_info: MapInfo, robot_cell: tuple[int, int]
) -> tuple[int, float] | None:
    """Padded start index and its distance (cells) from the robot's cell.

    The robot's own cell when passable; else the nearest passable cell within
    SNAP_RADIUS_M; None when there is none or the robot is off the map.
    """
    row, col = robot_cell
    if not (0 <= row < map_info.height and 0 <= col < map_info.width):
        return None
    stride = map_info.width + 2
    max_cells = SNAP_RADIUS_M / map_info.resolution
    reach = math.floor(max_cells)
    nearby = [
        (math.hypot(d_row, d_col), (row + d_row + 1) * stride + col + d_col + 1)
        for d_row in range(-reach, reach + 1)
        for d_col in range(-reach, reach + 1)
        if 0 <= row + d_row < map_info.height and 0 <= col + d_col < map_info.width
    ]
    usable = [
        (snap_cells, padded)
        for snap_cells, padded in nearby
        if snap_cells <= max_cells and passable[padded]
    ]
    if not usable:
        return None
    snap_cells, padded = min(usable)
    return padded, snap_cells


def path_distance_field(
    map_data: Sequence[int],
    map_info: MapInfo,
    robot_cell: tuple[int, int],
    clearance_cells: Sequence[float],
    min_clearance_cells: float,
) -> PathField | None:
    """Dijkstra from the robot's (row, col) cell over passable cells.

    clearance_cells is clearance_field's output; min_clearance_cells is the
    robot's radius in cells. Returns None when the robot has no passable start
    cell (see snapped_start).
    """
    passable = padded_passable(map_data, map_info, clearance_cells, min_clearance_cells)
    start = snapped_start(passable, map_info, robot_cell)
    if start is None:
        return None
    start_index, start_dist = start
    unoccupied = padded_unoccupied(map_data, map_info)
    stride = map_info.width + 2
    # (offset, cost, side, side): a diagonal step needs both side cells unoccupied;
    # a straight step names the step's own target twice.
    steps = (
        (-stride, 1.0, -stride, -stride),
        (stride, 1.0, stride, stride),
        (-1, 1.0, -1, -1),
        (1, 1.0, 1, 1),
        (-stride - 1, SQRT2, -stride, -1),
        (-stride + 1, SQRT2, -stride, 1),
        (stride - 1, SQRT2, stride, -1),
        (stride + 1, SQRT2, stride, 1),
    )
    dist_cells = [UNREACHED] * len(passable)
    parent = [-1] * len(passable)
    dist_cells[start_index] = start_dist
    heap = [(start_dist, start_index)]
    while heap:
        dist, cell = heapq.heappop(heap)
        if dist > dist_cells[cell]:
            continue
        for offset, cost, side_a, side_b in steps:
            neighbour = cell + offset
            new_dist = dist + cost
            if (
                passable[neighbour]
                and new_dist < dist_cells[neighbour]
                and unoccupied[cell + side_a]
                and unoccupied[cell + side_b]
            ):
                dist_cells[neighbour] = new_dist
                parent[neighbour] = cell
                heapq.heappush(heap, (new_dist, neighbour))
    return PathField(dist_cells, parent, map_info)
