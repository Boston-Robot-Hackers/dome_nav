#!/usr/bin/env python3
# test_depth_filter.py — which depth readings may mark an obstacle
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-14
# Updated: 2026-12-14
# Open Source Under MIT license

import math

import numpy as np
import pytest

from dome_nav.depth_filter import (
    CameraModel,
    MarkingBand,
    SteadyPlaces,
    heights_m,
    is_in_band,
    is_in_solid_patch,
    optical_points_m,
    rotation_matrix,
)

CAMERA = CameraModel(100.0, 100.0, 2.0, 1.0)
# A level camera's x, y, z axes (right, down, forward) in a floor frame.
LEVEL_CAMERA_XYZW = (-0.5, 0.5, -0.5, 0.5)
MIN_AREA_M2 = 0.0010


class TestGeometry:
    def test_a_pixel_becomes_a_point_at_its_depth(self):
        depth_mm = np.zeros((3, 5), dtype=np.uint16)
        depth_mm[1, 2] = 1000
        depth_mm[2, 4] = 2000
        points_m = optical_points_m(depth_mm, CAMERA)
        assert points_m[1, 2] == pytest.approx([0.0, 0.0, 1.0])
        assert points_m[2, 4] == pytest.approx([0.04, 0.02, 2.0])
        assert points_m[0, 0, 2] == 0.0

    def test_rotation_turns_forward_to_left_for_a_quarter_turn(self):
        half = math.sqrt(0.5)
        quarter_turn = rotation_matrix((0.0, 0.0, half, half))
        assert quarter_turn @ [1, 0, 0] == pytest.approx([0, 1, 0], abs=1e-6)

    def test_a_level_camera_sees_forward_left_and_up(self):
        to_floor = rotation_matrix(LEVEL_CAMERA_XYZW)
        assert to_floor @ [0, 0, 1] == pytest.approx([1, 0, 0])
        assert to_floor @ [1, 0, 0] == pytest.approx([0, -1, 0])
        assert to_floor @ [0, 1, 0] == pytest.approx([0, 0, -1])

    def test_height_is_measured_from_the_floor_not_the_camera(self):
        up = rotation_matrix(LEVEL_CAMERA_XYZW)[2]
        points_m = np.array([[0.0, 0.15, 1.0], [0.0, 0.05, 1.0], [0.0, -0.1, 1.0]])
        assert heights_m(points_m, up, 0.15) == pytest.approx([0.0, 0.1, 0.25])


class TestMarkingBand:
    BAND = MarkingBand(min_height_m=0.04, max_height_m=0.30, max_range_m=1.5)

    @pytest.mark.parametrize(
        "point_m, height_m, is_marking",
        [
            ((0.0, 0.0, 1.0), 0.10, True),
            ((0.0, 0.0, 1.0), 0.03, False),  # the floor
            ((0.0, 0.0, 1.0), 0.31, False),  # the robot passes under
            ((0.0, 0.0, 0.0), 0.10, False),  # no reading
            ((0.0, 0.0, 1.6), 0.10, False),
            ((1.2, 0.0, 1.2), 0.10, False),  # 1.7 m away, though 1.2 m ahead
            ((0.0, 0.4, 1.45), 0.10, True),  # range is level: depth below is free
        ],
    )
    def test_limits(self, point_m, height_m, is_marking):
        in_band = is_in_band(np.array([point_m]), np.array([height_m]), self.BAND)
        assert in_band.tolist() == [is_marking]


class TestSteadyPlaces:
    PLACE = np.array([[1.0, 0.0, 0.1]])
    ELSEWHERE = np.array([[1.0, 0.5, 0.1]])
    NOTHING = np.zeros((0, 3))

    def steady_per_frame(self, frames, frames_in_a_row=3, tolerance_m=0.03):
        places = SteadyPlaces(frames_in_a_row, tolerance_m)
        return [places.update(frame).tolist() for frame in frames]

    def test_a_still_object_is_steady_from_the_last_frame_needed(self):
        steady = self.steady_per_frame([self.PLACE] * 4)
        assert steady == [[False], [False], [True], [True]]

    @pytest.mark.parametrize("gap", [NOTHING, ELSEWHERE])
    def test_one_missed_frame_starts_the_count_again(self, gap):
        frames = [self.PLACE] * 3 + [gap] + [self.PLACE] * 3
        steady = self.steady_per_frame(frames)
        assert steady[2] == [True]
        assert steady[4:] == [[False], [False], [True]]

    def test_only_the_steady_reading_of_a_frame_passes(self):
        flicker = [np.array([[2.0, side, 0.1]]) for side in (0.0, 0.3, 0.6)]
        frames = [np.vstack([self.PLACE, reading]) for reading in flicker]
        assert self.steady_per_frame(frames)[-1] == [True, False]

    @pytest.mark.parametrize("offset_m, is_steady", [(0.02, True), (0.04, False)])
    def test_the_same_place_means_within_the_tolerance(self, offset_m, is_steady):
        moved = self.PLACE + [offset_m, 0, 0]
        assert self.steady_per_frame([self.PLACE, self.PLACE, moved])[-1] == [is_steady]

    def test_a_reading_that_creeps_is_not_steady(self):
        # 2 cm a frame is within the tolerance of the frame before, not of the first.
        frames = [self.PLACE + [0.02 * i, 0, 0] for i in range(5)]
        assert not any(is_steady for (is_steady,) in self.steady_per_frame(frames))

    def test_one_frame_needs_no_earlier_ones(self):
        assert self.steady_per_frame([self.PLACE], frames_in_a_row=1) == [[True]]

    def test_no_frames_at_all_is_refused(self):
        with pytest.raises(ValueError):
            SteadyPlaces(0, 0.03)


def facing_square(depth_m: float, side_m: float, right_m: float = 0.0) -> np.ndarray:
    """Every pixel's point on a square that faces CAMERA, `right_m` off its axis."""
    pixel_m = depth_m / CAMERA.focal_x_px
    steps = np.arange(round(side_m / pixel_m)) * pixel_m
    right, down = np.meshgrid(steps + right_m, steps)
    return np.stack([right, down, np.full_like(right, depth_m)], -1).reshape(-1, 3)


class TestSolidPatch:
    TO_FLOOR = rotation_matrix(LEVEL_CAMERA_XYZW)

    def is_solid(self, points_m):
        return is_in_solid_patch(points_m, self.TO_FLOOR, CAMERA, MIN_AREA_M2)

    def test_no_points_gives_no_answers(self):
        assert self.is_solid(np.zeros((0, 3))).shape == (0,)

    @pytest.mark.parametrize("depth_m", [0.4, 0.8, 1.4])
    def test_size_decides_whatever_the_distance(self, depth_m):
        # 10 cm2 is the limit: 16 cm2 passes and 4 cm2 does not, near or far.
        assert self.is_solid(facing_square(depth_m, 0.04)).all()
        assert not self.is_solid(facing_square(depth_m, 0.02)).any()

    def test_small_patches_far_apart_do_not_add_up(self):
        small = [facing_square(0.5, 0.025, right_m) for right_m in (-0.3, 0.0, 0.3)]
        assert not self.is_solid(np.vstack(small)).any()

    def test_small_patches_in_touching_squares_add_up(self):
        touching = [facing_square(0.5, 0.025, right_m) for right_m in (0.01, 0.06)]
        assert self.is_solid(np.vstack(touching)).all()

    def test_floor_squares_that_meet_at_a_corner_touch(self):
        # The second is one floor square further off and one to the right.
        near, far = facing_square(0.52, 0.025, 0.01), facing_square(0.57, 0.025, 0.06)
        assert not self.is_solid(near).any()
        assert not self.is_solid(far).any()
        assert self.is_solid(np.vstack([near, far])).all()

    def test_a_small_patch_gains_nothing_from_a_large_one_elsewhere(self):
        large, small = facing_square(0.5, 0.05), facing_square(0.5, 0.02, 0.5)
        is_solid = self.is_solid(np.vstack([large, small]))
        assert is_solid[: len(large)].all()
        assert not is_solid[len(large) :].any()
