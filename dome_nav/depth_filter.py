#!/usr/bin/env python3
# depth_filter.py — depth image to points, and which of them may mark an obstacle
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-11
# Updated: 2026-12-11
# Open Source Under MIT license
"""The arithmetic behind the `depth_cloud` node (F37); no ROS here.

A depth image becomes one point per pixel in the camera's optical frame
(z forward, x right, y down). Each point's height above the floor follows
from the camera's pose.

Stereo depth on an empty floor gives readings that stand above it. They
flicker: they are seldom in the same pixel three frames running, while a real
object is. `SteadyMarks` keeps the pixels whose reading has been inside the
marking band (`MarkingBand`) in each of the last few frames; only those may
mark the costmap. "Above the floor" alone is not enough: a pixel that sees a
far wall and reads near for one frame would pass. The rule
compares the same pixel, so a narrow object loses its marks while the robot
turns and the image slides; the costmap keeps the marks it already has.
"""

from dataclasses import dataclass

import numpy as np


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


def up_axis(rotation_xyzw: tuple[float, float, float, float]) -> np.ndarray:
    """The floor frame's up direction, expressed in the camera's frame.

    `rotation_xyzw` is the quaternion that turns camera coordinates into
    floor-frame coordinates; this is the third row of its rotation matrix.
    """
    qx, qy, qz, qw = rotation_xyzw
    return np.array(
        [2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy)],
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


class SteadyMarks:
    """Pixels whose mask was set in each of the last few frames."""

    def __init__(self, frames_in_a_row: int):
        if frames_in_a_row < 1:
            raise ValueError(f"frames_in_a_row must be at least 1: {frames_in_a_row}")
        self.frames_in_a_row = frames_in_a_row
        self.run_lengths: np.ndarray | None = None

    def update(self, is_marking: np.ndarray) -> np.ndarray:
        """Take one frame's mask; return the pixels that may mark now."""
        if self.run_lengths is None:
            self.run_lengths = np.zeros(is_marking.shape, dtype=np.int32)
        longer = np.minimum(self.run_lengths + 1, self.frames_in_a_row)
        self.run_lengths = np.where(is_marking, longer, 0)
        return self.run_lengths >= self.frames_in_a_row
