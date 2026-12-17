#!/usr/bin/env python3
# map_files.py — write an occupancy grid as the .pgm and .yaml map_server reads
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-12-13
# Updated: 2026-12-17
# Open Source Under MIT license
"""Write a map as Nav2's `map_saver_cli` does, without starting that program.

`map_saver_cli` waits about 2 s for a `/map` message and gives up, and
slam_toolbox publishes one only every 10 s. `slam_manager` already holds the
latest map, so it writes the files itself.

The format is `map_saver_cli`'s trinary mode. Each cell becomes one grey byte:
free, occupied or unknown. The picture's first row is the map's highest y, so
the rows are written in reverse.

The yaml's `free_thresh` is for reading the picture back, where it must keep
the unknown grey from counting as free. It is not FREE_MAX, the limit on the
grid's own values; both are `map_saver_cli`'s.
"""

import os
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from dome_common.files import write_bytes_safely, write_text_safely

FREE_MAX = 25
OCCUPIED_MIN = 65
FREE_GREY = 254
OCCUPIED_GREY = 0
UNKNOWN_GREY = 205


@dataclass
class MapGrid:
    cells: Sequence[int]  # row-major from the origin; -1 unknown, else 0 to 100
    width: int
    height: int
    resolution_m: float
    origin_xy: tuple[float, float]


def pgm_bytes(grid: MapGrid) -> bytes:
    cells = np.asarray(grid.cells, dtype=np.int16).reshape(grid.height, grid.width)
    grey = np.full(cells.shape, UNKNOWN_GREY, dtype=np.uint8)
    grey[(cells >= 0) & (cells <= FREE_MAX)] = FREE_GREY
    grey[cells >= OCCUPIED_MIN] = OCCUPIED_GREY
    header = f"P5\n{grid.width} {grid.height}\n255\n".encode()
    return header + np.flipud(grey).tobytes()


def yaml_text(grid: MapGrid, image_name: str) -> str:
    x, y = grid.origin_xy
    return (
        f"image: {image_name}\n"
        "mode: trinary\n"
        f"resolution: {grid.resolution_m:.3f}\n"
        f"origin: [{x:.3f}, {y:.3f}, 0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196"
    )


def write_map_files(path_stem: str, grid: MapGrid) -> None:
    """Write `<path_stem>.pgm` and `<path_stem>.yaml`, replacing older ones."""
    write_bytes_safely(f"{path_stem}.pgm", pgm_bytes(grid))
    image_name = f"{os.path.basename(path_stem)}.pgm"
    write_text_safely(f"{path_stem}.yaml", yaml_text(grid, image_name))
