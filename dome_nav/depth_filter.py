#!/usr/bin/env python3
# depth_filter.py — depth image to points, and which of them may mark an obstacle
# Author: Pito Salas and Claude Code
# Version: 3
# Created: 2026-12-11
# Updated: 2026-12-15
# Open Source Under MIT license
"""The arithmetic behind the `depth_cloud` node (F37); no ROS here.

A depth image becomes one point per pixel in the camera's optical frame
(z forward, x right, y down). Each point's height above the floor follows
from the camera's pose.

The floor is assumed, not detected: a flat plane under the wheels, placed by
the camera's height and tilt in the robot's URDF. A plane fitted to real floor
readings had about 1 degree less tilt, so the floor reads about 2 cm low at
1 to 1.5 m and a 4 cm limit acts like 6 cm there. A robot that tips, on a rug
edge or a ramp, sees the floor ahead rise.

Stereo depth on an empty floor gives readings that stand above it. They
flicker, while a real object stays put. `SteadyPlaces` keeps a reading only if
each of the last few frames also had a reading inside the marking band
(`MarkingBand`) at the same place in the room. "Above the floor" alone is not
enough: a pixel that sees a far wall and reads near for one frame would pass.

Places are compared in a frame fixed to the room (`odom`), not pixel by pixel:
when the robot turns, the image slides and an object leaves its pixels. The
pixel rule this replaced never marked a can lying on its side that a turning
robot passed 0.4 m away.

Some false readings are steady, so a second rule follows: `is_in_solid_patch`
groups the steady readings on a grid of floor squares and drops a group that
shows too little surface to the camera. Area, not a count of readings, because
the same object covers more pixels the nearer it is.
"""

from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.spatial import cKDTree

FLOOR_SQUARE_M = 0.05


@dataclass(frozen=True)
class CameraModel:
    """Pinhole intrinsics of the depth image, in pixels."""

    focal_x_px: float
    focal_y_px: float
    centre_x_px: float
    centre_y_px: float


def optical_points_m(depth_mm: np.ndarray, camera: CameraModel) -> np.ndarray:
    """Points (rows, columns, 3) in metres; a pixel with no reading gives z = 0."""
    rows, columns = depth_mm.shape
    depth_m = depth_mm.astype(np.float32) / 1000.0
    right = (np.arange(columns, dtype=np.float32) - camera.centre_x_px) / (
        camera.focal_x_px
    )
    down = (np.arange(rows, dtype=np.float32) - camera.centre_y_px) / (
        camera.focal_y_px
    )
    return np.stack([right[None, :] * depth_m, down[:, None] * depth_m, depth_m], -1)


def rotation_matrix(rotation_xyzw: tuple[float, float, float, float]) -> np.ndarray:
    """The 3x3 matrix of a quaternion that turns camera coordinates into a frame's.

    Row by row, it holds that frame's x, y and z axes as the camera sees them;
    for the floor frame they are forward, left and up.
    """
    qx, qy, qz, qw = rotation_xyzw
    return np.array(
        [
            [
                1 - 2 * (qy * qy + qz * qz),
                2 * (qx * qy - qw * qz),
                2 * (qx * qz + qw * qy),
            ],
            [
                2 * (qx * qy + qw * qz),
                1 - 2 * (qx * qx + qz * qz),
                2 * (qy * qz - qw * qx),
            ],
            [
                2 * (qx * qz - qw * qy),
                2 * (qy * qz + qw * qx),
                1 - 2 * (qx * qx + qy * qy),
            ],
        ],
        dtype=np.float32,
    )


def heights_m(points_m: np.ndarray, up: np.ndarray, camera_height_m: float):
    """Height of each point above the floor."""
    return points_m @ up + camera_height_m


@dataclass(frozen=True)
class MarkingBand:
    """Where a reading may mark: the costmap marking source's own limits."""

    min_height_m: float
    max_height_m: float
    max_range_m: float


def is_in_band(points_m: np.ndarray, heights: np.ndarray, band: MarkingBand):
    """Pixels with a reading inside the band; range is level, from the camera."""
    level_range_m = np.hypot(points_m[..., 0], points_m[..., 2])
    return (
        (points_m[..., 2] > 0)
        & (heights >= band.min_height_m)
        & (heights <= band.max_height_m)
        & (level_range_m <= band.max_range_m)
    )


class SteadyPlaces:
    """Readings with another one near the same place in each of the last few frames."""

    def __init__(self, frames_in_a_row: int, tolerance_m: float):
        if frames_in_a_row < 1:
            raise ValueError(f"frames_in_a_row must be at least 1: {frames_in_a_row}")
        self.tolerance_m = tolerance_m
        self.earlier_frame_count = frames_in_a_row - 1
        self.earlier_frames: deque[cKDTree] = deque(maxlen=self.earlier_frame_count)

    def update(self, room_points_m: np.ndarray) -> np.ndarray:
        """Take one frame's (N, 3) points in a fixed frame; return which are steady."""
        is_steady = np.full(
            len(room_points_m), len(self.earlier_frames) == self.earlier_frame_count
        )
        for frame in self.earlier_frames:
            # A reading that failed an earlier frame is not looked up again.
            candidates = np.flatnonzero(is_steady)
            distance_m, _ = frame.query(
                room_points_m[candidates], distance_upper_bound=self.tolerance_m
            )
            is_steady[candidates] = np.isfinite(distance_m)  # inf: none near enough
        self.earlier_frames.append(cKDTree(room_points_m))
        return is_steady


def is_in_solid_patch(
    points_m: np.ndarray,
    floor_directions: np.ndarray,
    camera: CameraModel,
    min_area_m2: float,
) -> np.ndarray:
    """Which of the (N, 3) points belong to a patch showing enough surface.

    A patch is the points in touching floor squares, corners included. A pixel
    at depth z shows z * z / (focal_x * focal_y) of surface facing the camera;
    the floor plays no part in the area, only in the grouping.
    `floor_directions` is the floor frame's `rotation_matrix`.
    """
    if len(points_m) == 0:
        return np.zeros(0, dtype=bool)
    # The floor square of each point, counted from the grid's own corner.
    squares = np.floor(points_m @ floor_directions[:2].T / FLOOR_SQUARE_M).astype(int)
    squares -= squares.min(axis=0)
    # Number the groups of touching squares, then give each point its group.
    occupied = np.zeros(squares.max(axis=0) + 1, dtype=np.uint8)
    occupied[squares[:, 0], squares[:, 1]] = 1
    _, labels = cv2.connectedComponents(occupied, connectivity=8)
    patch_of_point = labels[squares[:, 0], squares[:, 1]]
    # Add up the surface per group; each point passes or fails with its group.
    pixel_area_m2 = points_m[:, 2] ** 2 / (camera.focal_x_px * camera.focal_y_px)
    patch_area_m2 = np.bincount(patch_of_point, weights=pixel_area_m2)
    return patch_area_m2[patch_of_point] >= min_area_m2


def one_per_cell(points_m: np.ndarray, cell_m: float) -> np.ndarray:
    """Indices of one point from each occupied cube of side cell_m, in (N, 3) points."""
    cells = np.floor(points_m / cell_m).astype(np.int64)
    _, first_indices = np.unique(cells, axis=0, return_index=True)
    return first_indices
