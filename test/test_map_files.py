#!/usr/bin/env python3
# test_map_files.py — the .pgm and .yaml written from an occupancy grid
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-13
# Updated: 2026-12-13
# Open Source Under MIT license
"""`map_saver_*` in fixtures/ were written by Nav2's `map_saver_cli` from the
grid in `saver_grid`; the files written here must match them byte for byte."""

from pathlib import Path

from dome_nav.map_files import (
    FREE_GREY,
    OCCUPIED_GREY,
    UNKNOWN_GREY,
    MapGrid,
    pgm_bytes,
    write_map_files,
)

FIXTURES = Path(__file__).parent / "fixtures"


def saver_grid() -> MapGrid:
    """13 x 8 cells, not square, holding -1 and every value from 0 to 100."""
    return MapGrid(
        cells=[-1, *range(101), -1, -1],
        width=13,
        height=8,
        resolution_m=0.05,
        origin_xy=(-1.1416, 2.25),
    )


def test_files_match_map_saver_cli(tmp_path):
    write_map_files(str(tmp_path / "map_saver"), saver_grid())
    for name in ("map_saver.pgm", "map_saver.yaml"):
        assert (tmp_path / name).read_bytes() == (FIXTURES / name).read_bytes()


def test_the_highest_row_comes_first():
    grid = MapGrid([0, 100, -1, 0], 2, 2, 0.05, (0.0, 0.0))
    expected = bytes([UNKNOWN_GREY, FREE_GREY, FREE_GREY, OCCUPIED_GREY])
    assert pgm_bytes(grid)[-4:] == expected


def test_writing_again_replaces_the_older_files(tmp_path):
    stem = str(tmp_path / "kitchen")
    write_map_files(stem, saver_grid())
    smaller = MapGrid([0], 1, 1, 0.05, (0.0, 0.0))
    write_map_files(stem, smaller)
    assert (tmp_path / "kitchen.pgm").read_bytes() == pgm_bytes(smaller)
