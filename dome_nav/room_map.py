#!/usr/bin/env python3
# room_map.py — load a saved map and clean its floor for the map builder (F48)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-08
# Updated: 2026-12-08
# Open Source Under MIT license
"""A saved SLAM map as arrays, and the cleaned floor that doors are looked for on.

A saved map is `<name>.pgm` with `<name>.yaml` beside it. The image is flipped on
loading so that row 0 is the bottom of the map: a cell is (row, col), and its
centre in the map frame is the origin plus (col + 0.5, row + 0.5) cells.

The *cleaned floor* is the free floor with two kinds of lidar artefact removed,
because both make false narrow places: small occupied groups standing in open
floor (a chair leg) become floor, and small enclosed pockets of unknown are
filled. Only the largest connected piece is kept. The cleaned floor is used to
find doors; areas are counted on the map's own free cells, never on this.
"""

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml

# slam_toolbox saves trinary maps: 254 free, 0 occupied, 205 unknown.
FREE_MIN_PIXEL = 250
OCCUPIED_MAX_PIXEL = 5
# An occupied group no wider than this, standing in free floor, is furniture
# or noise and not a wall: a wall is longer than a chair leg is wide.
CLUTTER_MAX_M = 0.3
# The share of a clutter group's border that must be free floor.
CLUTTER_FREE_BORDER = 0.7
# An enclosed pocket of unknown up to this area is a gap between lidar rays.
HOLE_MAX_M2 = 0.15

Cell = tuple[int, int]


@dataclass(frozen=True)
class SavedMap:
    name: str
    is_free: np.ndarray
    is_occupied: np.ndarray
    resolution_m: float
    origin_xy_m: tuple[float, float]


def load_saved_map(maps_dir: Path, name: str) -> SavedMap:
    """Read `<name>.pgm` and `<name>.yaml`; raises FileNotFoundError without both."""
    image_path = maps_dir / f"{name}.pgm"
    description = yaml.safe_load((maps_dir / f"{name}.yaml").read_text())
    pixels = cv2.imread(str(image_path), cv2.IMREAD_UNCHANGED)
    if pixels is None:
        raise FileNotFoundError(f"no readable map image at {image_path}")
    pixels = cv2.flip(pixels, 0)
    return SavedMap(
        name=name,
        is_free=pixels >= FREE_MIN_PIXEL,
        is_occupied=pixels <= OCCUPIED_MAX_PIXEL,
        resolution_m=float(description["resolution"]),
        origin_xy_m=(float(description["origin"][0]), float(description["origin"][1])),
    )


def cell_to_world(saved: SavedMap, row: float, col: float) -> tuple[float, float]:
    """Map-frame position, in metres to the centimetre, of a cell's centre."""
    return (
        round(float(saved.origin_xy_m[0] + (col + 0.5) * saved.resolution_m), 2),
        round(float(saved.origin_xy_m[1] + (row + 0.5) * saved.resolution_m), 2),
    )


def world_to_cell(saved: SavedMap, world_xy_m: tuple[float, float]) -> Cell:
    return (
        int((world_xy_m[1] - saved.origin_xy_m[1]) // saved.resolution_m),
        int((world_xy_m[0] - saved.origin_xy_m[0]) // saved.resolution_m),
    )


def clutter_removed(saved: SavedMap) -> np.ndarray:
    """The free floor plus every small occupied group that stands in free floor."""
    floor = saved.is_free.copy()
    max_cells = round(CLUTTER_MAX_M / saved.resolution_m)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        saved.is_occupied.astype(np.uint8), connectivity=8
    )
    for group in range(1, count):
        width, height = (
            stats[group, cv2.CC_STAT_WIDTH],
            stats[group, cv2.CC_STAT_HEIGHT],
        )
        if max(width, height) > max_cells:
            continue
        cells = labels == group
        border = cv2.dilate(cells.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        border &= ~cells
        if saved.is_free[border].mean() > CLUTTER_FREE_BORDER:
            floor |= cells
    return floor


def holes_filled(floor: np.ndarray, saved: SavedMap) -> np.ndarray:
    """The floor plus every small enclosed pocket that is mostly not occupied."""
    filled = floor.copy()
    max_cells = round(HOLE_MAX_M2 / saved.resolution_m**2)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        (~floor).astype(np.uint8), connectivity=4
    )
    for pocket in range(1, count):
        if stats[pocket, cv2.CC_STAT_AREA] > max_cells:
            continue
        cells = labels == pocket
        if saved.is_occupied[cells].mean() < 0.5:
            filled |= cells
    return filled


def cleaned_floor(saved: SavedMap) -> np.ndarray:
    """The largest connected piece of the floor, clutter removed and holes filled."""
    floor = holes_filled(clutter_removed(saved), saved)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        floor.astype(np.uint8), connectivity=4
    )
    if count < 2:
        raise ValueError(f"map {saved.name} has no free floor")
    return labels == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
