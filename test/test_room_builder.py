#!/usr/bin/env python3
# test_room_builder.py — doors and rooms of hand-drawn floors, and the builder command (F48)
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-12-08
# Updated: 2026-12-15
# Open Source Under MIT license

import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from dome_nav.room_builder import build_rooms, product_document, room_labels
from dome_nav.room_doors import DoorCut
from dome_nav.room_map import (
    SavedMap,
    cell_to_world,
    cleaned_floor,
    load_saved_map,
    world_to_cell,
)
from dome_nav.room_picture import draw_rooms

RESOLUTION_M = 0.05
ROOM_CELLS = 60  # a 3 m square room, 9 m2
WALL_CELLS = 4
ORIGIN_XY_M = (-1.0, 2.0)
BUILD_ROOMS = Path(__file__).parent.parent / "tools" / "build_rooms.py"


def two_rooms(openings, passage_cells=WALL_CELLS):
    """Two 3 m rooms, left and right of a wall; openings are (first_row, last_row)."""
    width = 2 * ROOM_CELLS + passage_cells + 2 * WALL_CELLS
    is_occupied = np.ones((ROOM_CELLS + 2 * WALL_CELLS, width), bool)
    rows = slice(WALL_CELLS, WALL_CELLS + ROOM_CELLS)
    left_end = WALL_CELLS + ROOM_CELLS
    is_occupied[rows, WALL_CELLS:left_end] = False
    is_occupied[
        rows, left_end + passage_cells : left_end + passage_cells + ROOM_CELLS
    ] = False
    for first_row, last_row in openings:
        is_occupied[first_row : last_row + 1, left_end : left_end + passage_cells] = (
            False
        )
    return is_occupied


def saved_from(is_occupied, name="drawn"):
    return SavedMap(
        name=name,
        is_free=~is_occupied,
        is_occupied=is_occupied,
        resolution_m=RESOLUTION_M,
        origin_xy_m=ORIGIN_XY_M,
    )


def write_saved_map(maps_dir, name, is_occupied):
    pixels = np.where(is_occupied, 0, 254).astype(np.uint8)
    cv2.imwrite(str(maps_dir / f"{name}.pgm"), cv2.flip(pixels, 0))
    description = {
        "image": f"{name}.pgm",
        "resolution": RESOLUTION_M,
        "origin": [ORIGIN_XY_M[0], ORIGIN_XY_M[1], 0],
    }
    (maps_dir / f"{name}.yaml").write_text(yaml.safe_dump(description))


def test_a_doorway_between_two_rooms_is_one_door():
    product = build_rooms(saved_from(two_rooms([(25, 42)])))
    assert len(product.doors) == 1
    door = product.doors[0]
    assert door.width_m == pytest.approx(0.9, abs=0.11)
    assert door.joins == ["R1", "R2"]
    assert [room.door_ids for room in product.rooms] == [["D1"], ["D1"]]
    assert [room.area_m2 for room in product.rooms] == pytest.approx(
        [9.0, 9.0], abs=0.5
    )
    assert all(room.is_centroid_in_room for room in product.rooms)


def test_a_table_beside_the_doorway_adds_no_door():
    is_occupied = two_rooms([(25, 42)])
    is_occupied[28:40, 44:56] = True  # a 0.6 m table, 0.4 m inside the left room's wall
    product = build_rooms(saved_from(is_occupied))
    assert len(product.doors) == 1
    assert len(product.rooms) == 2


def test_one_open_room_has_no_door_and_is_one_room():
    is_occupied = np.ones((ROOM_CELLS + 8, ROOM_CELLS + 8), bool)
    is_occupied[4:-4, 4:-4] = False
    product = build_rooms(saved_from(is_occupied))
    assert product.doors == []
    assert [room.area_m2 for room in product.rooms] == [9.0]


def test_a_floor_smaller_than_a_room_is_still_one_room():
    is_occupied = np.ones((28, 28), bool)
    is_occupied[4:-4, 4:-4] = False  # 1 m square
    product = build_rooms(saved_from(is_occupied))
    assert [room.area_m2 for room in product.rooms] == [1.0]


def test_two_doors_between_the_same_rooms_read_as_one_room():
    product = build_rooms(saved_from(two_rooms([(8, 23), (44, 59)])))
    assert product.doors == []
    assert len(product.rooms) == 1


def test_the_door_of_a_passage_is_its_narrowest_cut():
    is_occupied = two_rooms([(24, 43)], passage_cells=30)  # 1.0 m wide, 1.5 m long
    neck_col = WALL_CELLS + ROOM_CELLS + 22
    is_occupied[24:27, neck_col : neck_col + 3] = True  # narrows it to 0.85 m
    saved = saved_from(is_occupied)
    door = build_rooms(saved).doors[0]
    centre_col = world_to_cell(saved, door.centre_xy_m)[1]
    assert neck_col - 2 <= centre_col <= neck_col + 4
    assert door.width_m < 0.95


def test_a_chair_leg_in_the_doorway_does_not_hide_the_door():
    is_occupied = two_rooms([(25, 42)])
    is_occupied[33:35, 66:68] = True  # 0.1 m, in the middle of the opening
    saved = saved_from(is_occupied)
    assert cleaned_floor(saved)[33, 66]
    assert len(build_rooms(saved).doors) == 1


def test_areas_in_the_file_can_be_recomputed_from_the_file():
    saved = saved_from(two_rooms([(25, 42)]))
    document = product_document(build_rooms(saved), "2026-01-01")
    cuts = [
        DoorCut(
            end_cells=tuple(world_to_cell(saved, end) for end in door["ends"]),
            width_m=door["width_m"],
        )
        for door in document["doors"]
    ]
    labels, _ = room_labels(saved.is_free, cuts, RESOLUTION_M)
    for room in document["rooms"]:
        row, col = world_to_cell(saved, room["centroid"])
        cells = (labels == labels[row, col]).sum()
        assert room["area_m2"] == round(cells * RESOLUTION_M**2, 1)


def test_cell_and_world_positions_round_trip():
    saved = saved_from(two_rooms([(25, 42)]))
    assert cell_to_world(saved, 0, 0) == pytest.approx((-0.975, 2.025), abs=0.006)
    assert world_to_cell(saved, cell_to_world(saved, 17, 93)) == (17, 93)


def test_a_loaded_map_has_row_zero_at_the_bottom(tmp_path):
    is_occupied = two_rooms([(25, 42)])
    is_occupied[4:8, 4:8] = True  # a mark in the bottom-left corner of the left room
    write_saved_map(tmp_path, "drawn", is_occupied)
    saved = load_saved_map(tmp_path, "drawn")
    assert np.array_equal(saved.is_occupied, is_occupied)
    assert np.array_equal(saved.is_free, ~is_occupied)
    assert saved.origin_xy_m == ORIGIN_XY_M


def test_a_map_without_its_image_is_reported(tmp_path):
    write_saved_map(tmp_path, "drawn", two_rooms([(25, 42)]))
    (tmp_path / "drawn.pgm").unlink()
    with pytest.raises(FileNotFoundError):
        load_saved_map(tmp_path, "drawn")


def test_the_picture_tints_each_room_differently():
    saved = saved_from(two_rooms([(25, 42)]))
    document = product_document(build_rooms(saved), "2026-01-01")
    picture = draw_rooms(saved, document)
    scale = picture.shape[0] // saved.is_free.shape[0]
    corner_a = picture[picture.shape[0] - 10 * scale, 10 * scale]
    corner_b = picture[picture.shape[0] - 10 * scale, picture.shape[1] - 10 * scale]
    assert not np.array_equal(corner_a, corner_b)
    assert not np.array_equal(corner_a, [255, 255, 255])


def test_the_command_writes_both_products_and_leaves_the_map_alone(tmp_path):
    write_saved_map(tmp_path, "drawn", two_rooms([(25, 42)]))
    before = (
        (tmp_path / "drawn.pgm").read_bytes(),
        (tmp_path / "drawn.yaml").read_bytes(),
    )
    command = [sys.executable, str(BUILD_ROOMS), "drawn", "--maps-dir", str(tmp_path)]
    subprocess.run(command, check=True, capture_output=True)
    document = yaml.safe_load((tmp_path / "drawn.rooms.yaml").read_text())
    assert document["map"] == "drawn"
    assert document["frame"] == "map"
    assert [room["id"] for room in document["rooms"]] == ["R1", "R2"]
    assert set(document["rooms"][0]) == {"id", "area_m2", "centroid", "doors"}
    assert set(document["doors"][0]) == {"id", "width_m", "centre", "ends", "joins"}
    assert cv2.imread(str(tmp_path / "drawn.rooms.png")) is not None
    after = (
        (tmp_path / "drawn.pgm").read_bytes(),
        (tmp_path / "drawn.yaml").read_bytes(),
    )
    assert after == before


def test_the_command_stops_on_a_map_with_no_image(tmp_path):
    command = [sys.executable, str(BUILD_ROOMS), "absent", "--maps-dir", str(tmp_path)]
    result = subprocess.run(command, check=False, capture_output=True)
    assert result.returncode != 0
    assert not (tmp_path / "absent.rooms.yaml").exists()


def test_the_command_reads_maps_from_dome_home(tmp_path, monkeypatch):
    maps_dir = tmp_path / "slam_maps"
    maps_dir.mkdir()
    write_saved_map(maps_dir, "drawn", two_rooms([(25, 42)]))
    monkeypatch.setenv("DOME_HOME", str(tmp_path))
    command = [sys.executable, str(BUILD_ROOMS), "drawn"]
    subprocess.run(command, check=True, capture_output=True)
    assert (maps_dir / "drawn.rooms.yaml").exists()
