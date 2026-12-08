#!/usr/bin/env python3
# room_picture.py — the picture of a rooms-and-doors file over its saved map (F48)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-08
# Updated: 2026-12-08
# Open Source Under MIT license
"""Draw a rooms-and-doors document on the saved map it was built from.

The picture is made from the saved map and the document alone, with no
room-finding: the free floor is cut at each door's two ends, and the floor
round each room's centroid is that room. So the file and the picture cannot
disagree, and a picture can be redrawn for a file that was edited by hand.

Drawn: each room tinted, with its id and area at its centroid; each door's cut
with its id and width; a 1 m bar; the map frame's origin when it is on the map.
"""

import cv2
import numpy as np

from dome_nav.room_builder import nearest_free_label
from dome_nav.room_doors import DoorCut, with_cuts
from dome_nav.room_map import SavedMap, world_to_cell

PIXELS_PER_CELL = 5
ROOM_TINTS_BGR = [(255, 215, 200), (200, 235, 205), (205, 215, 255), (200, 240, 245)]
UNKNOWN_BGR = (150, 150, 150)
WALL_BGR = (30, 30, 30)
ROOM_INK_BGR = (150, 0, 120)
DOOR_INK_BGR = (0, 0, 220)
ORIGIN_INK_BGR = (0, 120, 0)
FONT = cv2.FONT_HERSHEY_SIMPLEX


def tinted_floor(saved: SavedMap, document: dict) -> np.ndarray:
    """One colour per cell: unknown, free, wall, and a tint for each room."""
    cuts = [
        DoorCut(
            end_cells=(
                world_to_cell(saved, door["ends"][0]),
                world_to_cell(saved, door["ends"][1]),
            ),
            width_m=door["width_m"],
        )
        for door in document["doors"]
    ]
    _, labels = cv2.connectedComponents(with_cuts(saved.is_free, cuts), connectivity=4)
    cells = np.full(saved.is_free.shape + (3,), UNKNOWN_BGR, np.uint8)
    cells[saved.is_free] = 255
    for number, room in enumerate(document["rooms"]):
        row, col = world_to_cell(saved, room["centroid"])
        cells[labels == nearest_free_label(labels, row, col)] = ROOM_TINTS_BGR[
            number % len(ROOM_TINTS_BGR)
        ]
    cells[saved.is_occupied] = WALL_BGR
    return cells


def pixel_of(saved: SavedMap, world_xy_m, height_cells: int) -> tuple[int, int]:
    """Picture position of a map-frame point; the picture's row 0 is the map's top."""
    col = (world_xy_m[0] - saved.origin_xy_m[0]) / saved.resolution_m
    row = (world_xy_m[1] - saved.origin_xy_m[1]) / saved.resolution_m
    return int(col * PIXELS_PER_CELL), int((height_cells - row) * PIXELS_PER_CELL)


def draw_legend(picture: np.ndarray, saved: SavedMap, origin_pixel: tuple[int, int]):
    bar_pixels = int(PIXELS_PER_CELL / saved.resolution_m)
    bottom = picture.shape[0]
    cv2.rectangle(picture, (14, bottom - 24), (14 + bar_pixels, bottom - 18), 0, -1)
    cv2.putText(picture, "1 m", (14, bottom - 30), FONT, 0.55, (0, 0, 0), 2)
    cv2.putText(picture, saved.name, (14, 28), FONT, 0.8, (0, 0, 0), 2)
    cv2.drawMarker(picture, origin_pixel, ORIGIN_INK_BGR, cv2.MARKER_CROSS, 16, 2)
    label_at = (origin_pixel[0] + 10, origin_pixel[1] - 8)
    cv2.putText(picture, "map origin (0, 0)", label_at, FONT, 0.5, ORIGIN_INK_BGR, 1)


def draw_rooms(saved: SavedMap, document: dict) -> np.ndarray:
    """The picture, as a BGR image, of a rooms-and-doors document on its map."""
    height_cells = saved.is_free.shape[0]
    picture = cv2.flip(
        cv2.resize(
            tinted_floor(saved, document),
            None,
            fx=PIXELS_PER_CELL,
            fy=PIXELS_PER_CELL,
            interpolation=cv2.INTER_NEAREST,
        ),
        0,
    )
    for door in document["doors"]:
        first, second = (pixel_of(saved, end, height_cells) for end in door["ends"])
        cv2.line(picture, first, second, DOOR_INK_BGR, 4)
        centre = pixel_of(saved, door["centre"], height_cells)
        text = f"{door['id']}  {door['width_m']:.2f} m"
        cv2.putText(
            picture, text, (centre[0] + 14, centre[1] + 5), FONT, 0.6, DOOR_INK_BGR, 2
        )
    for room in document["rooms"]:
        at = pixel_of(saved, room["centroid"], height_cells)
        cv2.drawMarker(picture, at, ROOM_INK_BGR, cv2.MARKER_TILTED_CROSS, 12, 2)
        cv2.putText(
            picture, room["id"], (at[0] + 10, at[1] - 6), FONT, 1.0, ROOM_INK_BGR, 2
        )
        area = f"{room['area_m2']:.1f} m2"
        cv2.putText(picture, area, (at[0] + 10, at[1] + 18), FONT, 0.6, ROOM_INK_BGR, 2)
    draw_legend(picture, saved, pixel_of(saved, (0.0, 0.0), height_cells))
    return picture
