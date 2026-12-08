#!/usr/bin/env python3
# room_builder.py — rooms and doors of a saved map, as a map product (F48)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-08
# Updated: 2026-12-08
# Open Source Under MIT license
"""Build the rooms-and-doors product of a saved map.

Doors are found on the cleaned floor (room_map, room_doors). Rooms are then
counted on the map's own free cells: cut the free floor at every door, and each
connected part of at least a room's area is a room. That keeps the file
checkable: anyone can redo the cut from the saved map and the doors' ends and
get the same areas. Free cells in smaller parts belong to no room, except that
a map too small to hold a room-sized part still has one room: its largest part.

A room is designated by its centroid, the mean position of its cells. In a room
that bends round a corner the centroid can lie outside it;
`is_centroid_in_room` says whether the free cell nearest the centroid is the
room's own, which is how a reader of the file finds the room again.

Ids hold within one map only: R1 is the largest room, doors are numbered in
order of position.
"""

from dataclasses import dataclass

import cv2
import numpy as np

from dome_nav.room_doors import ROOM_MIN_M2, DoorCut, find_doors, with_cuts
from dome_nav.room_map import SavedMap, cell_to_world, cleaned_floor

# How far from a door's cut, in cells, a room counts as touching it.
DOOR_REACH_CELLS = 3

XY = tuple[float, float]


@dataclass(frozen=True)
class Room:
    room_id: str
    area_m2: float
    centroid_xy_m: XY
    is_centroid_in_room: bool
    door_ids: list[str]


@dataclass(frozen=True)
class Door:
    door_id: str
    width_m: float
    centre_xy_m: XY
    ends_xy_m: tuple[XY, XY]
    joins: list[str]


@dataclass(frozen=True)
class RoomsProduct:
    map_name: str
    resolution_m: float
    free_area_m2: float
    rooms: list[Room]
    doors: list[Door]


def room_labels(is_free: np.ndarray, cuts: list[DoorCut], resolution_m: float):
    """Label image of the free floor cut at the doors, and the room labels by size."""
    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        with_cuts(is_free, cuts), connectivity=4
    )
    room_min_cells = ROOM_MIN_M2 / resolution_m**2
    by_size = sorted(range(1, count), key=lambda part: -stats[part, cv2.CC_STAT_AREA])
    rooms = [
        part for part in by_size if stats[part, cv2.CC_STAT_AREA] >= room_min_cells
    ]
    return labels, rooms or by_size[:1]


def nearest_free_label(labels: np.ndarray, row: float, col: float) -> int:
    """The label of the labelled cell nearest a position given in cells."""
    rows, cols = np.nonzero(labels)
    nearest = int(np.argmin((rows - row) ** 2 + (cols - col) ** 2))
    return int(labels[rows[nearest], cols[nearest]])


def rooms_touching(labels: np.ndarray, cut: DoorCut, room_ids: dict[int, str]):
    """Ids of the rooms with cells within DOOR_REACH_CELLS of a cut."""
    line = np.zeros(labels.shape, np.uint8)
    (row_a, col_a), (row_b, col_b) = cut.end_cells
    cv2.line(line, (col_a, row_a), (col_b, row_b), 1, 1)
    size = 2 * DOOR_REACH_CELLS + 1
    near = cv2.dilate(line, np.ones((size, size), np.uint8)) > 0
    return sorted(
        room_ids[part] for part in np.unique(labels[near]) if part in room_ids
    )


def door_of(saved: SavedMap, door_id: str, cut: DoorCut, joins: list[str]) -> Door:
    (row_a, col_a), (row_b, col_b) = cut.end_cells
    return Door(
        door_id=door_id,
        width_m=round(cut.width_m, 2),
        centre_xy_m=cell_to_world(saved, (row_a + row_b) / 2, (col_a + col_b) / 2),
        ends_xy_m=(
            cell_to_world(saved, row_a, col_a),
            cell_to_world(saved, row_b, col_b),
        ),
        joins=joins,
    )


def build_rooms(saved: SavedMap) -> RoomsProduct:
    """Find the doors of a saved map and the rooms they divide its free floor into."""
    cuts = find_doors(cleaned_floor(saved), saved.resolution_m)
    cuts.sort(key=lambda cut: (cut.end_cells[0][1], cut.end_cells[0][0]))
    labels, parts = room_labels(saved.is_free, cuts, saved.resolution_m)
    room_ids = {part: f"R{number}" for number, part in enumerate(parts, 1)}
    doors = [
        door_of(saved, f"D{number}", cut, rooms_touching(labels, cut, room_ids))
        for number, cut in enumerate(cuts, 1)
    ]
    cell_m2 = saved.resolution_m**2
    rooms = []
    for part in parts:
        rows, cols = np.nonzero(labels == part)
        rooms.append(
            Room(
                room_id=room_ids[part],
                area_m2=round(rows.size * cell_m2, 1),
                centroid_xy_m=cell_to_world(saved, rows.mean(), cols.mean()),
                is_centroid_in_room=nearest_free_label(labels, rows.mean(), cols.mean())
                == part,
                door_ids=[
                    door.door_id for door in doors if room_ids[part] in door.joins
                ],
            )
        )
    return RoomsProduct(
        map_name=saved.name,
        resolution_m=saved.resolution_m,
        free_area_m2=round(float(saved.is_free.sum()) * cell_m2, 1),
        rooms=rooms,
        doors=doors,
    )


def product_document(product: RoomsProduct, built_date: str) -> dict:
    """The product as the plain mapping written to `<map>.rooms.yaml`."""
    return {
        "map": product.map_name,
        "frame": "map",
        "built": built_date,
        "resolution_m": product.resolution_m,
        "free_area_m2": product.free_area_m2,
        "rooms": [
            {
                "id": room.room_id,
                "area_m2": room.area_m2,
                "centroid": list(room.centroid_xy_m),
                "doors": room.door_ids,
            }
            for room in product.rooms
        ],
        "doors": [
            {
                "id": door.door_id,
                "width_m": door.width_m,
                "centre": list(door.centre_xy_m),
                "ends": [list(end) for end in door.ends_xy_m],
                "joins": door.joins,
            }
            for door in product.doors
        ],
    }
