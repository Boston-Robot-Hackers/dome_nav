#!/usr/bin/env python3
# test_frontier_algorithm.py — unit tests for FrontierAlgorithm (pure Python, no ROS2)
# Author: Pito Salas and Claude Code
# Version: 9
# Created: 2026-11-26
# Updated: 2026-12-15
# Open Source Under MIT license

import json
import math
from pathlib import Path

import pytest
from explore_maps import grid_from_rows

from dome_nav.decision_record import decode_context
from dome_nav.explore_context import (
    ExploreContext,
    ExploreParams,
    GoalDecision,
    GoalOutcome,
    RenderContext,
)
from dome_nav.frontier_algorithm import FrontierAlgorithm
from dome_nav.frontier_explorer import MapInfo
from dome_nav.frontier_params import FrontierParams, merge_tuning


# Default frontier tuning for the tiny test maps: accept single-cell clusters,
# no min-distance floor, one buffer ring. Frontier tuning now lives in
# FrontierParams (F23 T03), constructed into the algorithm, not in ExploreParams.
def make_frontier_params(**overrides) -> FrontierParams:
    base = {
        "min_frontier_size": 1,
        "min_frontier_dist": 0.0,
        "frontier_buffer_cells": 1,
    }
    base.update(overrides)
    return FrontierParams(**base)


def make_algo(frontier: FrontierParams | None = None) -> FrontierAlgorithm:
    return FrontierAlgorithm(frontier_params=frontier or make_frontier_params())


def make_info(width: int, height: int, resolution: float = 1.0) -> MapInfo:
    return MapInfo(
        width=width,
        height=height,
        resolution=resolution,
        origin_x=0.0,
        origin_y=0.0,
    )


def flat_map(width: int, height: int, value: int) -> list[int]:
    return [value] * (width * height)


def make_ctx(
    map_data: list[int],
    map_info: MapInfo,
    robot_xy: tuple[float, float] = (0.0, 0.0),
    blacklist: set[tuple[float, float]] | None = None,
    start_xy: tuple[float, float] | None = None,
    shared: ExploreParams | None = None,
) -> ExploreContext:
    return ExploreContext(
        map_data=map_data,
        map_info=map_info,
        robot_xy=robot_xy,
        blacklist=blacklist or set(),
        start_xy=start_xy,
        params=shared or ExploreParams(),
    )


# --- no raw clusters → EXPLORED_DONE (algorithm owns the done-condition) ---


def test_next_goal_no_frontiers_all_free():
    algo = make_algo()
    info = make_info(3, 3)
    ctx = make_ctx(flat_map(3, 3, 0), info)
    decision = algo.next_goal(ctx)
    assert decision.outcome is GoalOutcome.EXPLORED_DONE
    assert decision.xy is None


def test_next_goal_no_frontiers_all_unknown():
    algo = make_algo()
    info = make_info(3, 3)
    ctx = make_ctx(flat_map(3, 3, -1), info)
    decision = algo.next_goal(ctx)
    assert decision.outcome is GoalOutcome.EXPLORED_DONE
    assert decision.xy is None


# --- next_goal returns NEW_GOAL carrying an (x, y) on a map with frontier cells ---


def test_next_goal_returns_xy_on_frontier_map():
    algo = make_algo()
    info = make_info(5, 1)
    # [free, free, free, unknown, unknown] → cells 0-2 free, 3-4 unknown
    # Cell 2 is free with unknown neighbor at cell 3 → frontier
    data = [0, 0, 0, -1, -1]
    ctx = make_ctx(data, info)
    decision = algo.next_goal(ctx)
    assert decision.outcome is GoalOutcome.NEW_GOAL
    assert isinstance(decision.xy, tuple)
    assert len(decision.xy) == 2


# --- preferred_goal_distance now lives in FrontierParams (F34 T03) ---


def test_next_goal_large_preferred_dist_picks_far_cluster():
    algo = make_algo(make_frontier_params(preferred_goal_distance=1000.0))
    info = make_info(10, 1)
    # free cells 2, 4, 8 each border an unknown neighbor -> 3 separate frontier
    # clusters at world x=2.5, 4.5, 8.5. Robot at x=0.
    data = [0, 0, 0, -1, 0, 0, 0, 0, 0, -1]
    ctx = make_ctx(data, info)
    decision = algo.next_goal(ctx)
    assert decision.outcome is GoalOutcome.NEW_GOAL
    assert decision.xy[0] > 7.0


def test_next_goal_zero_preferred_dist_picks_near_cluster():
    algo = make_algo(make_frontier_params(preferred_goal_distance=0.0))
    info = make_info(10, 1)
    data = [0, 0, 0, -1, 0, 0, 0, 0, 0, -1]
    ctx = make_ctx(data, info)
    decision = algo.next_goal(ctx)
    assert decision.outcome is GoalOutcome.NEW_GOAL
    assert decision.xy[0] < 3.0


# --- FrontierAlgorithm reads its tuning from FrontierParams (F23 T03) ---


def test_min_frontier_size_from_frontier_params_filters_small_cluster():
    # A 3-cell frontier is emitted with min_frontier_size=1 but suppressed (blocked)
    # when FrontierParams raises the floor to 5 — proving the algorithm reads
    # min_frontier_size from its FrontierParams, not from ExploreParams.
    info = make_info(6, 1)
    data = [0, 0, 0, 0, -1, -1]  # cells 1,2 form the buffer-ring frontier cluster
    ctx = make_ctx(data, info)
    permissive = make_algo(make_frontier_params(min_frontier_size=1))
    assert permissive.next_goal(ctx).outcome is GoalOutcome.NEW_GOAL
    strict = make_algo(make_frontier_params(min_frontier_size=5))
    assert strict.next_goal(ctx).outcome is GoalOutcome.NO_TARGETS_BLOCKED


def test_min_frontier_dist_from_frontier_params_filters_near_cell():
    # The sole frontier cell sits ~2.5m from the robot; a min_frontier_dist floor
    # above that distance filters it out -> blocked, showing min_frontier_dist is
    # read from FrontierParams.
    info = make_info(5, 1)
    data = [0, 0, 0, -1, -1]
    ctx = make_ctx(data, info, robot_xy=(0.0, 0.0))
    near_ok = make_algo(make_frontier_params(min_frontier_dist=0.0))
    assert near_ok.next_goal(ctx).outcome is GoalOutcome.NEW_GOAL
    too_close = make_algo(make_frontier_params(min_frontier_dist=100.0))
    assert too_close.next_goal(ctx).outcome is GoalOutcome.NO_TARGETS_BLOCKED


def test_frontier_buffer_cells_from_frontier_params_changes_frontier():
    # buffer_cells=0 keeps the frontier at the boundary cell touching unknown;
    # buffer_cells=2 pushes it two known cells inward, landing on a different world
    # x. Reading the value from FrontierParams changes which cell is chosen.
    info = make_info(6, 1)
    data = [0, 0, 0, 0, -1, -1]
    ctx = make_ctx(data, info, robot_xy=(0.0, 0.0))
    at_boundary = make_algo(
        make_frontier_params(frontier_buffer_cells=0, goal_inset_m=0.0)
    ).next_goal(ctx)
    inset = make_algo(
        make_frontier_params(frontier_buffer_cells=2, goal_inset_m=0.0)
    ).next_goal(ctx)
    assert at_boundary.outcome is GoalOutcome.NEW_GOAL
    assert inset.outcome is GoalOutcome.NEW_GOAL
    assert at_boundary.xy[0] != inset.xy[0]


# --- latest_clusters populated after each call ---


def test_latest_clusters_populated_after_call():
    algo = make_algo()
    assert algo.latest_clusters == []
    info = make_info(5, 1)
    data = [0, 0, 0, -1, -1]
    ctx = make_ctx(data, info)
    algo.next_goal(ctx)
    assert len(algo.latest_clusters) >= 1


def test_latest_clusters_empty_on_explored_map():
    algo = make_algo()
    info = make_info(3, 3)
    ctx = make_ctx(flat_map(3, 3, 0), info)
    algo.next_goal(ctx)
    assert algo.latest_clusters == []


# --- latest_diag set when None, cleared otherwise ---


def test_latest_diag_set_when_no_frontier():
    algo = make_algo()
    info = make_info(3, 3)
    ctx = make_ctx(flat_map(3, 3, 0), info)
    algo.next_goal(ctx)
    assert algo.latest_diag is not None
    assert isinstance(algo.latest_diag, dict)


def test_latest_diag_cleared_when_frontier_found():
    algo = make_algo()
    info = make_info(5, 1)
    data = [0, 0, 0, -1, -1]
    ctx = make_ctx(data, info)
    algo.next_goal(ctx)
    assert algo.latest_diag is None


def test_latest_diag_transitions():
    algo = make_algo()
    info = make_info(5, 1)
    ctx_empty = make_ctx(flat_map(5, 1, 0), info)
    algo.next_goal(ctx_empty)
    assert algo.latest_diag is not None
    ctx_frontier = make_ctx([0, 0, 0, -1, -1], info)
    algo.next_goal(ctx_frontier)
    assert algo.latest_diag is None


# --- clusters present but all blacklisted → NO_TARGETS_BLOCKED, not done ---


def test_blacklist_causes_blocked_when_only_frontier_filtered():
    info = make_info(6, 1)
    # 6x1: cells 0-3 free, 4-5 unknown. Cell 3 touches unknown directly and
    # is excluded under the buffer-cell rule; cell 2 (x=2.5) is the buffer
    # cell and the sole frontier.
    data = [0, 0, 0, 0, -1, -1]
    blacklist = {(2.5, 0.5)}
    algo = make_algo()
    ctx = make_ctx(
        data,
        info,
        blacklist=blacklist,
        shared=ExploreParams(blacklist_radius=1.0),
    )
    decision = algo.next_goal(ctx)
    assert decision.outcome is GoalOutcome.NO_TARGETS_BLOCKED
    assert decision.xy is None
    # Raw clusters do exist — this is a block, not exploration completion.
    assert len(algo.latest_clusters) >= 1


# --- goal_inset_m nudge is applied ---


def test_nudge_applied_goal_closer_than_raw_cell():
    algo = make_algo(make_frontier_params(goal_inset_m=0.3))
    # 10x1 map: cells 0-4 free, 5-9 unknown → frontier near cell 4 (x=4.5)
    info = make_info(10, 1)
    data = [0] * 5 + [-1] * 5
    ctx = make_ctx(data, info, robot_xy=(0.0, 0.0))
    decision = algo.next_goal(ctx)
    assert decision.outcome is GoalOutcome.NEW_GOAL
    result = decision.xy
    raw_dist = 4.5  # approximate distance of nearest frontier cell
    result_dist = math.sqrt(result[0] ** 2 + result[1] ** 2)
    assert result_dist < raw_dist


def test_nudge_amount_correct():
    inset = 0.3
    algo = make_algo(make_frontier_params(goal_inset_m=inset))
    # 10x1 map, cells 0-4 free, 5-9 unknown. Cell 4 touches unknown directly and
    # is excluded under the buffer-cell rule; cell 3 (x=3.5, y=0.5) is the buffer
    # cell and the sole frontier. Robot at origin.
    info = make_info(10, 1)
    data = [0] * 5 + [-1] * 5
    ctx = make_ctx(data, info, robot_xy=(0.0, 0.0))
    decision = algo.next_goal(ctx)
    assert decision.outcome is GoalOutcome.NEW_GOAL
    result = decision.xy
    raw_xy = (3.5, 0.5)
    raw_dist = math.sqrt(raw_xy[0] ** 2 + raw_xy[1] ** 2)
    result_dist = math.sqrt(result[0] ** 2 + result[1] ** 2)
    assert abs((raw_dist - result_dist) - inset) < 1e-6


# --- F15 novelty scoring opt-in ---


def unknown_row_map():
    # 5x3 grid, all free except row 0 fully unknown. Two candidate frontier
    # clusters: one reachable across the unknown row, one across a free row.
    info = make_info(5, 3, resolution=1.0)
    data = flat_map(5, 3, 0)
    for col in range(5):
        data[col] = -1  # row 0 unknown
    data[1 * 5 + 4] = -1  # single unknown by (row1,col4) → frontier near free row
    return data, info


def test_novelty_off_matches_default_selection():
    # With scoring off the algorithm returns exactly the distance-best goal.
    data, info = unknown_row_map()
    off = make_algo(make_frontier_params(use_novelty_scoring=False))
    on_default = make_algo(make_frontier_params())
    ctx = make_ctx(data, info, robot_xy=(0.5, 1.5))
    assert off.next_goal(ctx).xy == on_default.next_goal(ctx).xy
    assert off.latest_novelty is None


def test_novelty_on_sets_telemetry_score():
    data, info = unknown_row_map()
    algo = make_algo(make_frontier_params(use_novelty_scoring=True))
    decision = algo.next_goal(make_ctx(data, info, robot_xy=(0.5, 1.5)))
    if decision.outcome is GoalOutcome.NEW_GOAL:
        assert algo.latest_novelty is not None
        assert "novelty_score" in algo.telemetry_extra()


def test_novelty_off_omits_telemetry_score():
    data, info = unknown_row_map()
    algo = make_algo(make_frontier_params(use_novelty_scoring=False))
    algo.next_goal(make_ctx(data, info, robot_xy=(0.5, 1.5)))
    assert "novelty_score" not in algo.telemetry_extra()


# --- merge_tuning invariant: blacklist_radius must exceed goal_inset_m ---


def test_merge_tuning_rejects_radius_at_or_below_inset():
    # A cell's goal shifts with the robot, so a radius at or below the inset
    # would let a rejected cell back in.
    shared = ExploreParams(blacklist_radius=0.3)
    frontier = make_frontier_params(goal_inset_m=0.3)
    with pytest.raises(ValueError, match="blacklist_radius"):
        merge_tuning(shared, frontier)


def test_merge_tuning_accepts_default_radius_and_inset():
    tuning = merge_tuning(ExploreParams(), make_frontier_params())
    assert tuning.blacklist_radius > tuning.goal_inset_m


def test_merge_tuning_carries_scorer_weights_and_clearance():
    # T05: the F31 weights + clearance params round-trip through the merge, and the
    # shipped default enables clearance (w_clearance > 0) to fix the wall-hug.
    frontier = make_frontier_params(
        w_distance=2.0,
        w_novelty=3.0,
        w_clearance=4.0,
        robot_radius=0.2,
        clearance_margin_m=0.07,
    )
    tuning = merge_tuning(ExploreParams(), frontier)
    assert (tuning.w_distance, tuning.w_novelty, tuning.w_clearance) == (2.0, 3.0, 4.0)
    assert tuning.robot_radius == 0.2
    assert tuning.clearance_margin_m == 0.07
    assert merge_tuning(ExploreParams(), FrontierParams()).w_clearance > 0.0


def test_session_params_include_novelty_settings():
    algo = make_algo(make_frontier_params(use_novelty_scoring=True))
    params = algo.session_params()
    assert params["use_novelty_scoring"] is True


def test_session_params_include_the_goal_floors():
    algo = make_algo(
        make_frontier_params(
            robot_radius=0.2, clearance_margin_m=0.07, min_goal_dist_m=0.6
        )
    )
    params = algo.session_params()
    assert params["robot_radius"] == 0.2
    assert params["clearance_margin_m"] == 0.07
    assert params["min_goal_dist_m"] == 0.6


# --- F39: ROS-free hooks (marker_spec, frontier_count, apply_params) ---


def half_known_ctx():
    # 6x3 grid: left half free, right half unknown -> one frontier cluster (col 1).
    data = [0, 0, 0, -1, -1, -1] * 3
    return make_ctx(data, make_info(6, 3), robot_xy=(0.5, 1.5))


def make_render_ctx(info, is_exploring=True, blacklist=None, goal_xy=None):
    return RenderContext(
        is_exploring=is_exploring,
        map_info=info,
        robot_xy=(0.5, 1.5),
        blacklist=blacklist or set(),
        goal_xy=goal_xy,
        params=ExploreParams(),
        patience=14,
    )


def test_frontier_count_counts_clusters_after_a_tick():
    algo = make_algo()
    ctx = half_known_ctx()
    algo.next_goal(ctx)
    assert algo.frontier_count(make_render_ctx(ctx.map_info)) == 1


def test_frontier_count_zero_before_any_tick():
    assert make_algo().frontier_count(make_render_ctx(None)) == 0


def test_frontier_count_excludes_clusters_below_min_size():
    algo = make_algo(make_frontier_params(min_frontier_size=10))
    ctx = half_known_ctx()
    algo.next_goal(ctx)
    assert algo.frontier_count(make_render_ctx(ctx.map_info)) == 0


def test_marker_spec_lists_frontier_cells_in_world_coords():
    algo = make_algo()
    ctx = half_known_ctx()
    algo.next_goal(ctx)
    spec = algo.marker_spec(
        make_render_ctx(ctx.map_info, blacklist={(9.0, 9.0)}, goal_xy=(1.0, 1.0))
    )
    assert spec.is_exploring is True
    assert sorted(spec.frontier_points) == [(1.5, 0.5), (1.5, 1.5), (1.5, 2.5)]
    assert spec.blacklist_points == [(9.0, 9.0)]
    assert spec.goal_xy == (1.0, 1.0)


def test_marker_spec_has_no_frontier_points_when_not_exploring():
    algo = make_algo()
    ctx = half_known_ctx()
    algo.next_goal(ctx)
    spec = algo.marker_spec(make_render_ctx(ctx.map_info, is_exploring=False))
    assert spec.frontier_points == []


def test_apply_params_replaces_frontier_params():
    algo = FrontierAlgorithm()
    tuned = make_frontier_params(min_frontier_size=42)
    algo.apply_params(tuned)
    assert algo.frontier_params.min_frontier_size == 42
    assert FrontierAlgorithm.tuning_cls is FrontierParams


# --- TF46.14: a blocked decision says whether anything could still change ---

THU08_END = (
    Path(__file__).parent / "fixtures" / "explore-2026-12-03-thu08-end.decisions.jsonl"
)


def test_blocked_by_min_distance_is_settled_and_counted():
    info = make_info(5, 1)
    ctx = make_ctx([0, 0, 0, -1, -1], info, robot_xy=(0.0, 0.0))
    algo = make_algo(make_frontier_params(min_frontier_dist=100.0))
    decision = algo.next_goal(ctx)
    assert decision.outcome is GoalOutcome.NO_TARGETS_BLOCKED
    assert decision.is_settled
    assert algo.telemetry_extra()["dropped"] == {"keep_beyond_min_dist": 1}


def test_blocked_by_too_small_clusters_is_settled():
    info = make_info(6, 1)
    ctx = make_ctx([0, 0, 0, 0, -1, -1], info)
    algo = make_algo(make_frontier_params(min_frontier_size=5))
    assert algo.next_goal(ctx).is_settled


def test_blocked_by_max_distance_is_not_settled():
    info = make_info(5, 1)
    ctx = make_ctx([0, 0, 0, -1, -1], info, robot_xy=(0.0, 0.0))
    algo = make_algo(make_frontier_params(max_frontier_dist=0.1))
    decision = algo.next_goal(ctx)
    assert decision.outcome is GoalOutcome.NO_TARGETS_BLOCKED
    assert not decision.is_settled


def test_blocked_by_blacklist_is_not_settled():
    info = make_info(6, 1)
    ctx = make_ctx(
        [0, 0, 0, 0, -1, -1],
        info,
        blacklist={(2.5, 0.5)},
        shared=ExploreParams(blacklist_radius=1.0),
    )
    assert not make_algo().next_goal(ctx).is_settled


def thu08_end_decision(blacklist: list) -> GoalDecision:
    record = json.loads(THU08_END.read_text())
    record["blacklist"] = blacklist
    # look_pass off: these tests are about settling, which a look goal would hide.
    tuning = FrontierParams(**record["algorithm"]["tuning"], look_pass=False)
    return FrontierAlgorithm(tuning).next_goal(decode_context(record))


def test_end_of_run_thu08_is_settled():
    # 8 large clusters left, every goal under the 0.37 m floor or under the robot.
    decision = thu08_end_decision([])
    assert decision.outcome is GoalOutcome.NO_TARGETS_BLOCKED
    assert decision.is_settled


def test_end_of_run_thu08_with_a_blacklisted_frontier_is_not_settled():
    assert not thu08_end_decision([[3.35, -3.23]]).is_settled


def test_session_params_record_the_path_distance_flag():
    algo = make_algo(make_frontier_params(use_path_distance=True))
    assert algo.session_params()["use_path_distance"] is True


def test_session_params_record_the_look_settings():
    algo = make_algo(make_frontier_params(look_pass=False, look_on_the_way_m=1.0))
    params = algo.session_params()
    assert params["look_pass"] is False
    assert params["look_on_the_way_m"] == 1.0
    assert params["look_max_count"] == 15
    assert params["look_max_s"] == 300.0


# --- is the active goal still reachable (I38) ---

DOOR_OPEN_ROWS = ["###########", "#....#....#", "#.........#", "#....#....#"]
DOOR_SHUT_ROWS = ["###########", "#....#....#", "#....#....#", "#....#....#"]
GOAL_PAST_DOOR_XY = (8.5, 2.5)


def is_reachable(rows, goal_xy, resolution=1.0, robot_xy=(1.5, 2.5), **overrides):
    grid, info = grid_from_rows(rows, resolution)
    algo = make_algo(make_frontier_params(**{"use_path_distance": True, **overrides}))
    return algo.is_goal_reachable(make_ctx(grid, info, robot_xy), goal_xy)


def test_goal_is_unreachable_once_the_door_shuts():
    assert is_reachable(DOOR_OPEN_ROWS, GOAL_PAST_DOOR_XY)
    assert not is_reachable(DOOR_SHUT_ROWS, GOAL_PAST_DOOR_XY)


def test_goal_just_off_the_drivable_floor_is_still_reachable():
    # A map update put a goal the robot then reached on a blocked cell.
    rows = ["#" * 20] + ["#" + "." * 18 + "#"] * 18 + ["#" * 20]
    beside_wall_xy = (0.5, 0.075)
    assert is_reachable(rows, beside_wall_xy, resolution=0.05, robot_xy=(0.5, 0.5))


def test_goal_is_kept_when_the_pick_ignores_paths():
    assert is_reachable(DOOR_SHUT_ROWS, GOAL_PAST_DOOR_XY, use_path_distance=False)


def test_goal_is_kept_when_the_robot_has_no_start_cell():
    robot_off_map_xy = (-5.0, -5.0)
    assert is_reachable(DOOR_SHUT_ROWS, GOAL_PAST_DOOR_XY, robot_xy=robot_off_map_xy)


# --- a spot near a frontier no goal reaches, and what is left (I38) ---

# A 3-cell gap (0.3 m) in the far wall is too narrow for the robot (0.17 m radius).
NARROW_GAP_ROWS = (
    ["#" * 21] + ["#" + "." * 19 + "#"] * 16 + ["#" * 9 + "..." + "#" * 9, "?" * 21]
)


def narrow_gap_decision(algo, robot_xy=(1.05, 0.4)):
    grid, info = grid_from_rows(NARROW_GAP_ROWS, 0.1)
    return algo.next_goal(make_ctx(grid, info, robot_xy))


def narrow_gap_algo(**overrides):
    base = {
        "min_frontier_size": 3,
        "frontier_buffer_cells": 0,
        "use_path_distance": True,
        "near_frontier_m": 0.5,
    }
    return make_algo(make_frontier_params(**{**base, **overrides}))


def test_an_unreached_frontier_gets_one_stop_near_it():
    algo = narrow_gap_algo()
    first = narrow_gap_decision(algo)
    assert first.outcome is GoalOutcome.NEW_GOAL
    gap_xy = (1.05, 1.75)
    assert math.dist(first.xy, gap_xy) <= 0.5
    second = narrow_gap_decision(algo, robot_xy=first.xy)
    assert second.outcome is GoalOutcome.NO_TARGETS_BLOCKED
    assert second.is_settled
    assert algo.frontiers_left() == 1


@pytest.mark.parametrize(
    "overrides",
    [{"near_frontier_m": 0.0}, {"near_frontier_m": 0.1}, {"min_frontier_size": 4}],
    ids=["off", "spot too far", "frontier too small"],
)
def test_no_stop_near_a_frontier(overrides):
    decision = narrow_gap_decision(narrow_gap_algo(**overrides))
    assert decision.outcome is GoalOutcome.NO_TARGETS_BLOCKED


def test_frontiers_left_leaves_out_small_ones_and_those_past_the_radius():
    algo = narrow_gap_algo(min_frontier_size=4)
    narrow_gap_decision(algo)
    assert algo.frontiers_left() == 0

    algo = narrow_gap_algo()
    grid, info = grid_from_rows(NARROW_GAP_ROWS, 0.1)
    start_xy = (1.05, 0.4)
    shared = ExploreParams(max_explore_radius=1.0)
    algo.next_goal(make_ctx(grid, info, start_xy, start_xy=start_xy, shared=shared))
    assert algo.frontiers_left() == 0


def test_frontiers_left_is_unknown_until_the_sessions_first_pick():
    algo = narrow_gap_algo()
    assert algo.frontiers_left() is None
    narrow_gap_decision(algo)
    algo.start_session()
    assert algo.frontiers_left() is None
