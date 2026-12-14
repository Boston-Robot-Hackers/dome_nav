#!/usr/bin/env python3
# depth_scene.py — made-up depth images of a floor with boxes on it, for tests
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-14
# Updated: 2026-12-14
# Open Source Under MIT license
"""What the robot's depth camera would see of a flat floor with boxes on it.

The camera is the robot's: 160 x 90 pixels, 14.5 cm up, tilted 5 degrees down.
A box stands on the floor at a place in the room, so moving or turning the robot
changes the picture as it would for the real camera. Readings carry no noise.
"""

import math
from dataclasses import dataclass

import numpy as np

ROWS, COLUMNS = 90, 160
FOCAL_PX = 120.0
CAMERA_HEIGHT_M = 0.145
CAMERA_FORWARD_M = 0.13
TILT_DOWN_RAD = math.radians(5.0)
MAX_DEPTH_M = 6.0


@dataclass(frozen=True)
class Box:
    """A box on the floor, square to the room's axes."""

    centre_x_m: float
    centre_y_m: float
    length_m: float
    width_m: float
    height_m: float


@dataclass(frozen=True)
class RobotPose:
    x_m: float = 0.0
    y_m: float = 0.0
    heading_rad: float = 0.0


def camera_to_base() -> np.ndarray:
    """Columns are the camera's right, down and forward axes in the robot's frame."""
    sin_tilt, cos_tilt = math.sin(TILT_DOWN_RAD), math.cos(TILT_DOWN_RAD)
    return np.array([[0, -sin_tilt, cos_tilt], [-1, 0, 0], [0, -cos_tilt, -sin_tilt]])


def camera_to_room(robot: RobotPose) -> tuple[np.ndarray, np.ndarray]:
    """The camera's rotation and position in the room."""
    sin_turn, cos_turn = math.sin(robot.heading_rad), math.cos(robot.heading_rad)
    turn = np.array([[cos_turn, -sin_turn, 0], [sin_turn, cos_turn, 0], [0, 0, 1]])
    position = turn @ [CAMERA_FORWARD_M, 0, CAMERA_HEIGHT_M]
    return turn @ camera_to_base(), position + [robot.x_m, robot.y_m, 0]


def depth_to_box(directions: np.ndarray, origin: np.ndarray, box: Box) -> np.ndarray:
    """Depth at which each pixel's ray enters the box; inf where it misses."""
    centre = np.array([box.centre_x_m, box.centre_y_m, box.height_m / 2])
    half = np.array([box.length_m, box.width_m, box.height_m]) / 2
    with np.errstate(divide="ignore"):
        near = (centre - half - origin) / directions
        far = (centre + half - origin) / directions
    enters = np.minimum(near, far).max(axis=-1)
    leaves = np.maximum(near, far).min(axis=-1)
    return np.where((enters <= leaves) & (enters > 0), enters, np.inf)


def depth_image_mm(robot: RobotPose, boxes: list[Box]) -> np.ndarray:
    """The depth image, uint16 millimetres, 0 where nothing is near enough."""
    down_px, right_px = np.mgrid[:ROWS, :COLUMNS]
    rays = np.stack(
        [
            (right_px - COLUMNS / 2) / FOCAL_PX,
            (down_px - ROWS / 2) / FOCAL_PX,
            np.ones((ROWS, COLUMNS)),
        ],
        axis=-1,
    )
    rotation, origin = camera_to_room(robot)
    directions = rays @ rotation.T
    falls = directions[..., 2] < 0
    depth_m = np.full((ROWS, COLUMNS), np.inf)
    depth_m[falls] = -origin[2] / directions[falls][:, 2]
    for box in boxes:
        depth_m = np.minimum(depth_m, depth_to_box(directions, origin, box))
    depth_m[depth_m > MAX_DEPTH_M] = 0.0
    return np.round(depth_m * 1000).astype(np.uint16)
