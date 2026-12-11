#!/usr/bin/env python3
# floor_clutter.py — which floor just ahead does not look like open floor
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-11
# Updated: 2026-12-11
# Open Source Under MIT license
"""The image rule behind the `floor_clutter` node (F54); no ROS here.

Free floor is a large, even region, or the boundary between two different
ones (a carpet edge). Everything else is clutter: a sock, a cable, a strip.
Nothing is named and no reference image is kept.

1. The floor part of the image is cut into square blocks, each described by
   its mean Lab colour and its texture (mean gradient).
2. Neighbouring blocks that look alike are joined into regions.
3. A region is *clean* if it is large, thick, spans enough of the width, and
   runs out of the picture at a side. The last two are what stop a shoe or a
   sock from counting as a floor of its own: up close it can span the width.
4. A block outside every clean region is clutter, unless two clean regions of
   different colour lie near it.
5. Small isolated groups of clutter are noise and count as clean.
"""

from dataclasses import dataclass

import cv2
import numpy as np

from dome_nav.depth_filter import CameraModel

# rows above the floor zone that its blur and gradient reach into
FILTER_MARGIN_PX = 8


@dataclass(frozen=True)
class ClutterRule:
    """Thresholds settled on the robot's own floors (TF54.1)."""

    block_px: int = 8
    max_lightness_step: float = 10.0
    max_colour_step: float = 4.0
    max_texture_ratio: float = 3.0
    min_zone_share: float = 0.04
    min_thickness_blocks: float = 3.0
    min_width_share: float = 0.4
    boundary_window_blocks: int = 3
    min_boundary_colour_step: float = 12.0
    min_clutter_blocks: int = 5


def block_features(image_bgr: np.ndarray, top_row: int, block_px: int) -> np.ndarray:
    """(rows, columns, 4): mean L, a, b and texture of each block below top_row."""
    first_row = max(0, top_row - FILTER_MARGIN_PX)
    lab = cv2.cvtColor(image_bgr[first_row:], cv2.COLOR_BGR2LAB).astype(np.float32)
    smooth = cv2.GaussianBlur(lab[:, :, 0], (0, 0), 1.0)
    texture = np.hypot(
        cv2.Sobel(smooth, cv2.CV_32F, 1, 0), cv2.Sobel(smooth, cv2.CV_32F, 0, 1)
    )
    pixels = np.dstack([lab, texture])[top_row - first_row :]
    rows, columns = pixels.shape[0] // block_px, pixels.shape[1] // block_px
    whole_blocks = pixels[: rows * block_px, : columns * block_px]
    return whole_blocks.reshape(rows, block_px, columns, block_px, 4).mean((1, 3))


def is_alike(one: np.ndarray, other: np.ndarray, rule: ClutterRule) -> np.ndarray:
    """Whether each pair of blocks looks like the same surface."""
    step = np.abs(one - other)
    rougher = np.maximum(one[..., 3], other[..., 3])
    smoother = np.maximum(np.minimum(one[..., 3], other[..., 3]), 1.0)
    return (
        (step[..., 0] < rule.max_lightness_step)
        & (np.hypot(step[..., 1], step[..., 2]) < rule.max_colour_step)
        & (rougher < rule.max_texture_ratio * smoother)
    )


def region_labels(features: np.ndarray, rule: ClutterRule) -> np.ndarray:
    """A region number per block; alike neighbours share one.

    Blocks go on the even cells of a doubled grid and the links between alike
    neighbours on the odd cells, so connected components joins linked blocks
    only.
    """
    rows, columns, _ = features.shape
    linked = np.zeros((2 * rows - 1, 2 * columns - 1), dtype=np.uint8)
    linked[::2, ::2] = 1
    linked[::2, 1::2] = is_alike(features[:, :-1], features[:, 1:], rule)
    linked[1::2, ::2] = is_alike(features[:-1], features[1:], rule)
    _, labels = cv2.connectedComponents(linked, connectivity=4)
    return labels[::2, ::2]


def is_clean_region(is_member: np.ndarray, rule: ClutterRule) -> bool:
    """Whether one region is large, wide and thick enough to be open floor."""
    if not (is_member[:, 0].any() or is_member[:, -1].any()):
        return False
    if is_member.mean() < rule.min_zone_share:
        return False
    occupied_columns = np.flatnonzero(is_member.any(axis=0))
    width_blocks = occupied_columns[-1] - occupied_columns[0] + 1
    if width_blocks < rule.min_width_share * is_member.shape[1]:
        return False
    padded = np.pad(is_member, 1).astype(np.uint8)
    thickness = cv2.distanceTransform(padded, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    return thickness.max() >= rule.min_thickness_blocks


def is_boundary(
    features: np.ndarray,
    clean_labels: np.ndarray,
    row: int,
    column: int,
    rule: ClutterRule,
) -> bool:
    """Whether clean regions of different colour meet near this block.

    `clean_labels` is 0 outside the clean regions. Colours are compared near
    the block only, since one floor changes colour with distance.
    """
    reach = rule.boundary_window_blocks
    window = (
        slice(max(0, row - reach), row + reach + 1),
        slice(max(0, column - reach), column + reach + 1),
    )
    nearby = clean_labels[window]
    colours = [
        features[window][nearby == label][:, :3].mean(axis=0)
        for label in np.unique(nearby[nearby > 0])
    ]
    return any(
        np.linalg.norm(one - other) > rule.min_boundary_colour_step
        for i, one in enumerate(colours)
        for other in colours[i + 1 :]
    )


def without_small_groups(is_marked: np.ndarray, min_blocks: int) -> np.ndarray:
    """Drop groups of touching marks smaller than `min_blocks`."""
    _, labels, stats, _ = cv2.connectedComponentsWithStats(
        is_marked.astype(np.uint8), connectivity=8
    )
    is_kept = stats[:, cv2.CC_STAT_AREA] >= min_blocks
    is_kept[0] = False
    return is_kept[labels]


def clutter_blocks(features: np.ndarray, rule: ClutterRule) -> np.ndarray:
    """(rows, columns) bool: the blocks that are not open floor."""
    labels = region_labels(features, rule)
    clean = [n for n in np.unique(labels) if is_clean_region(labels == n, rule)]
    clean_labels = np.where(np.isin(labels, clean), labels, 0)
    is_clutter = clean_labels == 0
    if len(clean) > 1:
        for row, column in np.argwhere(is_clutter):
            is_clutter[row, column] = not is_boundary(
                features, clean_labels, row, column, rule
            )
    return without_small_groups(is_clutter, rule.min_clutter_blocks)


def clear_blocks(is_clutter: np.ndarray) -> np.ndarray:
    """The blocks seen clean with no clutter nearer to the robot.

    The last row is the nearest. The costmap clears along the whole ray to a
    clean block, so a block behind clutter would erase the clutter's mark.
    """
    return np.logical_and.accumulate(~is_clutter[::-1], axis=0)[::-1]


@dataclass(frozen=True)
class FloorZone:
    """The judged part of the image, and where its blocks lie on the floor."""

    top_row: int
    block_points_m: np.ndarray  # (rows, columns, 3), camera optical frame


def rotation_matrix(rotation_xyzw: tuple[float, float, float, float]) -> np.ndarray:
    qx, qy, qz, qw = rotation_xyzw
    return np.array(
        [
            [1 - 2 * (qy**2 + qz**2), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx**2 + qz**2), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx**2 + qy**2)],
        ]
    )


def pixel_rays(
    rows_px: np.ndarray, columns_px: np.ndarray, camera: CameraModel
) -> np.ndarray:
    """(rows, columns, 3): each pixel's direction in the camera's frame, z = 1."""
    columns, rows = np.meshgrid(columns_px, rows_px)
    return np.stack(
        [
            (columns - camera.centre_x_px) / camera.focal_x_px,
            (rows - camera.centre_y_px) / camera.focal_y_px,
            np.ones(rows.shape),
        ],
        axis=-1,
    )


def depths_to_floor_m(floor_rays: np.ndarray, camera_height_m: float) -> np.ndarray:
    """Depth at which each ray, turned into the floor frame, meets the floor.

    Every ray must point below the horizon.
    """
    return -camera_height_m / floor_rays[..., 2]


def floor_zone(
    image_shape: tuple[int, int],
    camera: CameraModel,
    camera_position_m: np.ndarray,
    camera_to_floor: np.ndarray,
    max_range_m: float,
    rule: ClutterRule,
) -> FloorZone:
    """The whole blocks, up from the image's bottom, within `max_range_m`."""
    height_px, width_px = image_shape
    tops_px = np.arange(height_px - rule.block_px, -1, -rule.block_px)[::-1]
    centre_rays = pixel_rays(tops_px, np.array([camera.centre_x_px]), camera)[:, 0]
    floor_rays = centre_rays @ camera_to_floor.T
    is_floor = floor_rays[:, 2] < 0
    tops_px, floor_rays = tops_px[is_floor], floor_rays[is_floor]
    depths_m = depths_to_floor_m(floor_rays, camera_position_m[2])
    ahead_m = camera_position_m[0] + depths_m * floor_rays[:, 0]
    tops_px = tops_px[ahead_m <= max_range_m]
    if len(tops_px) < 2 * rule.min_thickness_blocks:
        raise ValueError(
            f"max_range_m {max_range_m} leaves {len(tops_px)} block rows of floor"
            " in view, too few to judge"
        )
    half_block = rule.block_px / 2
    lefts_px = np.arange(0, width_px - rule.block_px + 1, rule.block_px)
    rays = pixel_rays(tops_px + half_block, lefts_px + half_block, camera)
    depths_m = depths_to_floor_m(rays @ camera_to_floor.T, camera_position_m[2])
    points_m = rays * depths_m[..., None]
    return FloorZone(int(tops_px[0]), points_m)
