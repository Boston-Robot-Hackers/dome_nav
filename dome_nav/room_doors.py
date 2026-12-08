#!/usr/bin/env python3
# room_doors.py — find the doors of a floor: narrow cuts that split it (F48)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-08
# Updated: 2026-12-08
# Open Source Under MIT license
"""Doors on a cleaned floor mask.

A *cut* is a straight wall-to-wall line through a narrow place. A cut is a
door candidate only if removing it splits the floor into two parts, each at
least a room's area: a gap between pieces of furniture fails that, because the
floor stays joined round them.

A doorway is rarely one line. Along a passage many neighbouring cuts split the
floor the same way, give or take the passage's own floor. Cuts whose splits
differ by less than a room's area are one *passage*, and each passage gives one
door: its narrowest cut. Trying every cut, not only the locally narrowest
ones, is what makes the door land in the same place on different maps of the
same floor.

Cuts are tried at the cells of the floor's skeleton (Zhang-Suen thinning), which
runs down the middle of every passage. Two doors joining the same two rooms are
not found: neither cut splits the floor alone.
"""

import math
from dataclasses import dataclass

import cv2
import numpy as np

# A part of the floor smaller than this is an alcove or a passage, not a room.
ROOM_MIN_M2 = 4.0
# Wider than a double door is an opening between two areas, not a door.
DOOR_MAX_WIDTH_M = 1.6
# The robot's radius: a place narrower than the robot is not a way through.
DOOR_MIN_HALF_WIDTH_M = 0.17
CUT_THICKNESS_CELLS = 2

Cell = tuple[int, int]


@dataclass(frozen=True)
class DoorCut:
    end_cells: tuple[Cell, Cell]
    width_m: float


@dataclass(frozen=True)
class SplittingCut:
    cut: DoorCut
    sides: tuple[np.ndarray, np.ndarray]


def thinned(mask: np.ndarray) -> np.ndarray:
    """Zhang-Suen thinning: the one-cell-wide skeleton of a boolean mask."""
    image = np.pad(mask.astype(np.uint8), 1)
    core = image[1:-1, 1:-1]
    while True:
        removed = 0
        for is_second_pass in (False, True):
            north, north_east, east = image[:-2, 1:-1], image[:-2, 2:], image[1:-1, 2:]
            south_east, south, south_west = (
                image[2:, 2:],
                image[2:, 1:-1],
                image[2:, :-2],
            )
            west, north_west = image[1:-1, :-2], image[:-2, :-2]
            ring = [north, north_east, east, south_east, south, south_west]
            ring += [west, north_west]
            neighbours = sum(cell.astype(np.int16) for cell in ring)
            transitions = sum(
                ((ring[i] == 0) & (ring[(i + 1) % 8] == 1)).astype(np.int16)
                for i in range(8)
            )
            removable = (core == 1) & (neighbours >= 2) & (neighbours <= 6)
            removable &= transitions == 1
            if is_second_pass:
                removable &= (north * east * west == 0) & (north * south * west == 0)
            else:
                removable &= (north * east * south == 0) & (east * south * west == 0)
            removed += int(removable.sum())
            core[removable] = 0
        if removed == 0:
            return core > 0


def wall_end(floor: np.ndarray, start: Cell, unit: tuple[float, float], reach: int):
    """The first cell off the floor, walking from start along unit (row, col)."""
    row, col = start
    for half_step in range(1, 2 * reach + 1):
        row = round(start[0] + unit[0] * half_step / 2)
        col = round(start[1] + unit[1] * half_step / 2)
        is_inside = 0 <= row < floor.shape[0] and 0 <= col < floor.shape[1]
        if not is_inside or not floor[row, col]:
            break
    return row, col


def cut_through(floor: np.ndarray, cell: Cell, resolution_m: float) -> DoorCut:
    """The wall-to-wall line through cell, along the direction to its nearest wall."""
    reach = math.ceil(DOOR_MAX_WIDTH_M / resolution_m)
    top, left = max(0, cell[0] - reach), max(0, cell[1] - reach)
    window = floor[top : cell[0] + reach + 1, left : cell[1] + reach + 1]
    wall_rows, wall_cols = np.nonzero(~window)
    row_offsets, col_offsets = wall_rows + top - cell[0], wall_cols + left - cell[1]
    nearest = int(np.argmin(row_offsets**2 + col_offsets**2))
    length = math.hypot(row_offsets[nearest], col_offsets[nearest])
    unit = (row_offsets[nearest] / length, col_offsets[nearest] / length)
    first = wall_end(floor, cell, unit, reach)
    second = wall_end(floor, cell, (-unit[0], -unit[1]), reach)
    width_m = math.hypot(first[0] - second[0], first[1] - second[1]) * resolution_m
    return DoorCut(end_cells=(first, second), width_m=width_m)


def with_cuts(floor: np.ndarray, cuts: list[DoorCut]) -> np.ndarray:
    """The floor as a uint8 image with each cut's cells removed."""
    image = floor.astype(np.uint8)
    for cut in cuts:
        (row_a, col_a), (row_b, col_b) = cut.end_cells
        cv2.line(image, (col_a, row_a), (col_b, row_b), 0, CUT_THICKNESS_CELLS)
    return image


def split_sides(floor: np.ndarray, cut: DoorCut, room_min_cells: float):
    """The two room-sized parts a cut leaves, or None if it does not split the floor."""
    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        with_cuts(floor, [cut]), connectivity=4
    )
    rooms = [
        part
        for part in range(1, count)
        if stats[part, cv2.CC_STAT_AREA] >= room_min_cells
    ]
    if len(rooms) != 2:
        return None
    return labels == rooms[0], labels == rooms[1]


def splitting_cuts(floor: np.ndarray, resolution_m: float) -> list[SplittingCut]:
    """Every cut through a narrow skeleton cell that splits the floor into two rooms."""
    clearance_m = (
        cv2.distanceTransform(floor.astype(np.uint8), cv2.DIST_L2, 5) * resolution_m
    )
    is_narrow = (clearance_m >= DOOR_MIN_HALF_WIDTH_M) & (
        clearance_m <= DOOR_MAX_WIDTH_M / 2
    )
    room_min_cells = ROOM_MIN_M2 / resolution_m**2
    found = []
    for row, col in zip(*np.nonzero(thinned(floor) & is_narrow), strict=True):
        cut = cut_through(floor, (int(row), int(col)), resolution_m)
        if cut.width_m > DOOR_MAX_WIDTH_M:
            continue
        sides = split_sides(floor, cut, room_min_cells)
        if sides is not None:
            found.append(SplittingCut(cut, sides))
    return found


def passages(cuts: list[SplittingCut], room_min_cells: float) -> list[list[DoorCut]]:
    """Group cuts whose splits differ by less than a room's area."""
    groups: list[tuple[np.ndarray, list[DoorCut]]] = []
    for candidate in cuts:
        for reference_side, members in groups:
            is_same_split = any(
                (side ^ reference_side).sum() < room_min_cells
                for side in candidate.sides
            )
            if is_same_split:
                members.append(candidate.cut)
                break
        else:
            groups.append((candidate.sides[0], [candidate.cut]))
    return [members for _, members in groups]


def find_doors(floor: np.ndarray, resolution_m: float) -> list[DoorCut]:
    """One door per passage of the cleaned floor: its narrowest splitting cut."""
    room_min_cells = ROOM_MIN_M2 / resolution_m**2
    grouped = passages(splitting_cuts(floor, resolution_m), room_min_cells)
    return [min(members, key=lambda cut: cut.width_m) for members in grouped]
