#!/usr/bin/env python3
# test_path_distance.py — path length over the grid, and its use in goal picks (F30)
# Author: Pito Salas and Claude Code
# Version: 3
# Created: 2026-12-01
# Updated: 2026-12-15
# Open Source Under MIT license

import math
import time

import pytest
from explore_maps import (
    FRONTIER_A_XY,
    FRONTIER_B_XY,
    grid_from_rows,
    room_ctx,
    two_room_ctx,
)

from dome_nav.explore_context import GoalOutcome
from dome_nav.frontier_algorithm import FrontierAlgorithm
from dome_nav.frontier_explorer import (
    NO_PATH,
    cell_to_world,
    clearance_field,
    find_frontier_clusters,
    frontier_diag,
    nudge_toward_robot,
    world_to_cell,
)
from dome_nav.frontier_params import FrontierParams
from dome_nav.path_distance import SNAP_RADIUS_M, path_distance_field

ROBOT_RADIUS_M = 0.17


def field_for(rows, robot_cell, resolution=1.0):
    grid, info = grid_from_rows(rows, resolution)
    field = path_distance_field(
        grid, info, robot_cell, clearance_field(grid, info), ROBOT_RADIUS_M / resolution
    )
    return field, info


def open_room(size: int) -> list[str]:
    return ["#" * size] + ["#" + "." * (size - 2) + "#"] * (size - 2) + ["#" * size]


def tuned(**overrides) -> FrontierParams:
    base = {
        "min_frontier_size": 1,
        "min_frontier_dist": 0.0,
        "frontier_buffer_cells": 0,
        "w_clearance": 0.0,
        "preferred_goal_distance": 1.0,
    }
    return FrontierParams(**{**base, **overrides})


# --- the field ---


def test_straight_and_diagonal_lengths_are_exact():
    field, info = field_for(open_room(20), (2, 2))
    assert field.length_m(2 * info.width + 15) == pytest.approx(13.0)
    assert field.length_m(12 * info.width + 12) == pytest.approx(10 * math.sqrt(2))


def test_off_axis_length_is_within_the_eight_connected_bound():
    # 8-connected steps overstate an off-axis line by at most 8.3%.
    field, info = field_for(open_room(30), (2, 2))
    straight_m = math.hypot(20, 8)
    length_m = field.length_m(10 * info.width + 22)
    assert straight_m <= length_m <= straight_m * 1.083


def test_corridor_length_goes_round_the_corner():
    rows = [
        "#########",
        "#.......#",
        "#######.#",
        "#######.#",
        "#######.#",
        "#########",
    ]
    field, info = field_for(rows, (1, 1))
    # 6 cells along, then 3 down; the corner is cut by no diagonal.
    assert field.length_m(4 * info.width + 7) == pytest.approx(9.0)


def test_cell_behind_a_closed_wall_has_no_path():
    rows = ["#######", "#..#..#", "#..#..#", "#######"]
    field, info = field_for(rows, (1, 1))
    assert field.length_m(1 * info.width + 5) is None
    assert field.length_m(2 * info.width + 2) is not None


def test_unknown_cells_are_not_crossed():
    rows = ["#######", "#..?..#", "#..?..#", "#######"]
    field, info = field_for(rows, (1, 1))
    assert field.length_m(1 * info.width + 5) is None


@pytest.mark.parametrize(("gap_cells", "is_passed"), [(4, False), (12, True)])
def test_gap_narrower_than_the_robot_is_not_passed(gap_cells, is_passed):
    # 0.05 m cells: a 0.2 m gap is under the 0.34 m robot, a 0.6 m gap is not.
    wall_row = "#" * 14 + "." * gap_cells + "#" * (40 - 14 - gap_cells)
    rows = (
        ["#" * 40]
        + ["#" + "." * 38 + "#"] * 15
        + [wall_row]
        + ["#" + "." * 38 + "#"] * 15
        + ["#" * 40]
    )
    field, info = field_for(rows, (8, 20), resolution=0.05)
    far_side = field.length_m(24 * info.width + 20)
    assert (far_side is not None) is is_passed


def test_no_diagonal_step_past_a_wall_corner():
    blocked, info = field_for(["####", "#.##", "##.#", "####"], (1, 1))
    assert blocked.length_m(2 * info.width + 2) is None
    one_side, info = field_for(["####", "#.##", "#..#", "####"], (1, 1))
    assert one_side.length_m(2 * info.width + 2) == pytest.approx(2.0)


def test_diagonal_streak_of_free_cells_in_unknown_is_followed():
    # Free space along a sparse lidar ray: one cell wide, unknown on both sides.
    rows = ["?????", "?.???", "??.??", "???.?", "?????"]
    field, info = field_for(rows, (1, 1))
    assert field.length_m(3 * info.width + 3) == pytest.approx(2 * math.sqrt(2))


# --- start cell: snap and fallback ---


def test_robot_against_a_wall_starts_from_the_nearest_passable_cell():
    # Robot 2 cells (0.1 m) from the wall; cells need 3.4 cells of clearance.
    field, info = field_for(open_room(40), (20, 2), resolution=0.05)
    assert field is not None
    assert field.length_m(20 * info.width + 2) is None
    snapped_m = field.length_m(20 * info.width + 4)
    assert 0.0 < snapped_m <= SNAP_RADIUS_M


def test_robot_with_no_passable_cell_nearby_has_no_field():
    corridor = ["#" * 40] + ["#" + "." * 38 + "#"] * 4 + ["#" * 40]
    field, _ = field_for(corridor, (2, 20), resolution=0.05)
    assert field is None


def test_robot_off_the_map_has_no_field():
    field, _ = field_for(open_room(10), (-1, 3))
    assert field is None


# --- the goal inset along the path ---

WALL_END_ROWS = (
    ["#" * 20]
    + ["#" + "." * 9 + "#" + "." * 8 + "#"] * 14
    + ["#" + "." * 18 + "#"] * 4
    + ["#" * 20]
)


def test_path_inset_stays_on_the_frontier_side_of_a_wall():
    grid, info = grid_from_rows(WALL_END_ROWS, resolution=0.1)
    field = path_distance_field(grid, info, (5, 5), clearance_field(grid, info), 1.0)
    frontier_cell = 5 * info.width + 12
    robot_xy = cell_to_world(5 * info.width + 5, info)
    straight = nudge_toward_robot(cell_to_world(frontier_cell, info), robot_xy, 0.3)
    assert world_to_cell(straight, info)[1] < 10
    goal_cell = field.goal_cell(frontier_cell, 0.3)
    assert goal_cell % info.width > 10
    inset_m = field.length_m(frontier_cell) - field.length_m(goal_cell)
    assert 0.3 <= inset_m < 0.3 + 0.1 * math.sqrt(2)


def test_path_inset_in_open_space_matches_the_straight_nudge():
    grid, info = grid_from_rows(open_room(40), resolution=0.1)
    field = path_distance_field(grid, info, (5, 5), clearance_field(grid, info), 1.0)
    frontier_cell = 5 * info.width + 30
    robot_xy = cell_to_world(5 * info.width + 5, info)
    straight = nudge_toward_robot(cell_to_world(frontier_cell, info), robot_xy, 0.3)
    goal_xy = cell_to_world(field.goal_cell(frontier_cell, 0.3), info)
    assert math.dist(goal_xy, straight) <= 0.1


def test_path_shorter_than_the_inset_returns_the_frontier_cell():
    grid, info = grid_from_rows(open_room(40), resolution=0.1)
    field = path_distance_field(grid, info, (5, 5), clearance_field(grid, info), 1.0)
    near_cell = 5 * info.width + 7
    assert field.goal_cell(near_cell, 0.3) == near_cell


def test_inset_of_an_unreached_cell_raises():
    field, info = field_for(["#######", "#..#..#", "#######"], (1, 1))
    with pytest.raises(ValueError, match="no path"):
        field.goal_cell(1 * info.width + 5, 0.3)


# --- goal picks ---


def pick(ctx, **overrides):
    algorithm = FrontierAlgorithm(tuned(**overrides))
    return algorithm, algorithm.next_goal(ctx)


def test_flag_off_picks_the_frontier_through_the_wall():
    _, decision = pick(two_room_ctx())
    assert math.dist(decision.xy, FRONTIER_A_XY) <= 0.3


def test_flag_on_picks_the_frontier_nearer_by_path():
    algorithm, decision = pick(two_room_ctx(), use_path_distance=True)
    assert math.dist(decision.xy, FRONTIER_B_XY) <= 1.5
    assert algorithm.goal_path_m() > math.dist(decision.xy, (4.5, 1.5)) - 1.0


def test_frontier_with_no_path_is_never_picked():
    _, decision = pick(two_room_ctx(is_door_open=False), use_path_distance=True)
    assert math.dist(decision.xy, FRONTIER_B_XY) <= 1.5


def test_only_an_unreached_frontier_is_blocked_and_counted():
    ctx = two_room_ctx(is_door_open=False, has_frontier_b=False)
    algorithm, decision = pick(ctx, use_path_distance=True)
    assert decision.outcome is GoalOutcome.NO_TARGETS_BLOCKED
    assert algorithm.telemetry_extra()["all_cells_unreached"] == 1


def test_no_start_cell_falls_back_to_the_straight_line_pick():
    ctx = two_room_ctx()
    ctx.robot_xy = (5.5, 1.5)  # on the wall between the rooms
    _, straight = pick(ctx)
    algorithm, fallback = pick(ctx, use_path_distance=True)
    assert fallback.xy == straight.xy
    assert algorithm.goal_path_m() is None


def test_flag_off_has_no_path_length():
    algorithm, _ = pick(two_room_ctx())
    assert algorithm.goal_path_m() is None
    assert "path_m" not in algorithm.decision_record()


def test_decision_record_carries_path_lengths_when_on():
    algorithm = FrontierAlgorithm(
        FrontierParams(min_frontier_size=3, use_path_distance=True)
    )
    ctx = room_ctx()
    goal_xy = algorithm.next_goal(ctx).xy
    record = algorithm.decision_record()
    assert record["tuning"]["use_path_distance"] is True
    assert record["path_m"] >= math.dist(goal_xy, ctx.robot_xy) - 0.05
    for candidate in record["candidates"]:
        assert candidate["path_m"] >= candidate["dist_m"] - 0.05


# --- blocked report ---


def test_diag_counts_clusters_no_path_reaches():
    ctx = two_room_ctx(is_door_open=False)
    clusters = find_frontier_clusters(ctx.map_data, ctx.map_info, 0)
    field = path_distance_field(
        ctx.map_data,
        ctx.map_info,
        world_to_cell(ctx.robot_xy, ctx.map_info),
        clearance_field(ctx.map_data, ctx.map_info),
        ROBOT_RADIUS_M,
    )
    with_field = frontier_diag(clusters, ctx.map_info, ctx.robot_xy, 1, 0.0, 0.0, field)
    assert with_field["all_cells_unreached"] == 1
    without = frontier_diag(clusters, ctx.map_info, ctx.robot_xy, 1, 0.0, 0.0)
    assert "all_cells_unreached" not in without


# --- compute budget ---


def test_decision_on_a_large_map_is_bounded():
    # Loose bound for a busy machine; the Pi figure is recorded in TF30.8.
    ctx = room_ctx(size=240)
    algorithm = FrontierAlgorithm(
        FrontierParams(min_frontier_size=3, use_path_distance=True)
    )
    started = time.monotonic()
    decision = algorithm.next_goal(ctx)
    assert decision.outcome is GoalOutcome.NEW_GOAL
    assert time.monotonic() - started < 2.0


def test_only_an_unreached_frontier_is_settled_and_its_cells_counted():
    ctx = two_room_ctx(is_door_open=False, has_frontier_b=False)
    algorithm, decision = pick(ctx, use_path_distance=True)
    assert decision.is_settled
    dropped = algorithm.telemetry_extra()["dropped"]
    assert list(dropped) == [NO_PATH] and dropped[NO_PATH] > 0


def test_reached_cells_are_not_counted_as_unreached():
    algorithm, _ = pick(two_room_ctx(), use_path_distance=True)
    assert NO_PATH not in algorithm.latest_scored.dropped


# --- reaching near a cell (I38) ---


def test_cell_behind_a_wall_is_near_reached_only_from_within_the_radius():
    field, _ = field_for(["#######", "#..#..#", "#######"], (1, 1))
    assert field.is_near_reached((1, 2), 0.0)
    assert not field.is_near_reached((1, 4), 1.9)
    assert field.is_near_reached((1, 4), 2.0)


def test_a_cell_off_the_map_is_not_reached():
    field, _ = field_for(open_room(5), (2, 2))
    assert not field.is_near_reached((20, 20), 1.0)
    assert not field.is_near_reached((-20, 2), 1.0)
