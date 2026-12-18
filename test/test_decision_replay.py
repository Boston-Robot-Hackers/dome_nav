#!/usr/bin/env python3
# test_decision_replay.py — ranked candidates and decision replay (F41)
# Author: Pito Salas and Claude Code
# Version: 4
# Created: 2026-11-30
# Updated: 2026-12-18
# Open Source Under MIT license

import json
import math
from pathlib import Path

import pytest
from explore_maps import FRONTIER_B_XY, room_ctx, two_room_ctx

from dome_nav.decision_record import decode_context, encode_decision, read_decisions
from dome_nav.decision_replay import (
    has_no_path,
    live_goal,
    metre_cost_goal,
    no_clearance_bonus_goal,
    no_clearance_goal,
    path_distance_goal,
    replay_all,
    replay_record,
)
from dome_nav.explore_context import MapInfo
from dome_nav.frontier_algorithm import FrontierAlgorithm, top_candidates
from dome_nav.frontier_explorer import (
    CellCtx,
    build_registry,
    cell_to_world,
    clearance_field,
    metre_scorers,
    score_cells,
    score_clearance_bonus,
    score_distance_to_preferred,
    select_cell,
    world_to_cell,
)
from dome_nav.frontier_params import FrontierParams, FrontierTuning
from dome_nav.hello_world_algorithm import HelloWorldAlgorithm

ROBOT_RUN = (
    Path(__file__).parent
    / "fixtures"
    / "explore-2026-11-30-f41demo3-goal1.decisions.jsonl"
)
RESOLUTION = 0.05
INFO = MapInfo(width=1, height=1, resolution=RESOLUTION, origin_x=0.0, origin_y=0.0)
ROBOT_TUNING = FrontierTuning(preferred_goal_distance=2.0, goal_inset_m=0.3)


def cell_at(
    dist_m: float, clearance_m: float, y: float = 0.0, opening_m: float = 1.0
) -> CellCtx:
    return CellCtx(
        world_xy=(dist_m, y),
        cell_index=0,
        dist_to_robot_m=dist_m,
        cluster_length_m=opening_m,
        clearance_cells=clearance_m / RESOLUTION,
        goal_world_xy=(dist_m, y),
        goal_clearance_cells=clearance_m / RESOLUTION,
        map_data=[],
        map_info=INFO,
        robot_world_xy=(0.0, 0.0),
        start_world_xy=None,
        tuning=ROBOT_TUNING,
        blacklist=set(),
    )


# The design note's section 3 example: A near and tight, B far and open, and a
# farthest cell C that sets the distance spread to 8 m.
CELL_A = cell_at(2.3, 0.3)
CELL_B = cell_at(7.0, 1.5)
CELL_C = cell_at(10.3, 0.8)
LIVE_SCORERS = [(1.0, score_distance_to_preferred), (1.0, score_clearance_bonus)]
METRE_SCORERS = metre_scorers(ROBOT_TUNING)


def metre_totals(cells: list[CellCtx]) -> list[float]:
    return score_cells(cells, [], METRE_SCORERS, is_metres=True).totals


def recorded_decision(ctx, algorithm=None):
    algorithm = algorithm or FrontierAlgorithm(FrontierParams(min_frontier_size=3))
    goal_xy = algorithm.next_goal(ctx).xy
    record = encode_decision(ctx, 1, goal_xy, algorithm.decision_record())
    return json.loads(json.dumps(record))


# --- ranked candidates ---


def test_score_cells_best_matches_select_cell():
    cells = [CELL_A, CELL_B, CELL_C]
    scored = score_cells(cells, [], LIVE_SCORERS)
    assert scored.best_xy() == select_cell(cells, [], LIVE_SCORERS)


def test_components_sum_to_total():
    scored = score_cells([CELL_A, CELL_B, CELL_C], [], LIVE_SCORERS)
    for i, total in enumerate(scored.totals):
        weighted = [c["weighted"] for c in scored.components(i).values()]
        assert sum(weighted) == pytest.approx(total)


def test_score_cells_with_no_survivors_has_no_pick():
    scored = score_cells([CELL_A], [lambda cell: False], LIVE_SCORERS)
    assert scored.best_xy() is None


def test_top_candidates_start_with_the_pick_and_are_spaced():
    near_twin = cell_at(7.1, 1.5)  # 0.1 m from B: too close to list separately
    scored = score_cells([CELL_A, CELL_B, near_twin, CELL_C], [], LIVE_SCORERS)
    candidates = top_candidates(scored, count=5, spacing_m=0.5)
    assert candidates[0]["cell_xy"] == [7.0, 0.0]
    assert [c["cell_xy"][0] for c in candidates] == [7.0, 2.3, 10.3]


def test_decision_record_hook_on_a_real_map():
    ctx = room_ctx()
    algorithm = FrontierAlgorithm(FrontierParams(min_frontier_size=3))
    algorithm.next_goal(ctx)
    hook = algorithm.decision_record()
    assert 1 <= len(hook["candidates"]) <= 5
    assert hook["tuning"]["min_frontier_size"] == 3
    assert hook["nearest_candidate_m"] <= hook["candidates"][0]["dist_m"]


def test_algorithm_without_hook_still_runs():
    assert not hasattr(HelloWorldAlgorithm(), "decision_record")


# --- the section 3 example under each scorer ---


def test_live_scorer_drives_past_the_near_frontier():
    assert select_cell([CELL_A, CELL_B, CELL_C], [], LIVE_SCORERS) == CELL_B.world_xy


def test_without_clearance_the_near_frontier_wins():
    scorers = [(1.0, score_distance_to_preferred)]
    assert select_cell([CELL_A, CELL_B, CELL_C], [], scorers) == CELL_A.world_xy


def test_metre_cost_prefers_the_near_cramped_frontier():
    scored = score_cells([CELL_A, CELL_B, CELL_C], [], METRE_SCORERS, is_metres=True)
    assert scored.best_xy() == CELL_A.world_xy


def test_metre_cost_opening_bonus_is_capped():
    cap_m = ROBOT_TUNING.metre_opening_cap_m
    none, at_cap, past_cap = metre_totals(
        [cell_at(3.0, 1.0, opening_m=length_m) for length_m in (0.0, cap_m, 5 * cap_m)]
    )
    assert past_cap == pytest.approx(at_cap)
    assert none - at_cap == pytest.approx(ROBOT_TUNING.metre_w_opening * cap_m)


def test_metre_cost_a_big_opening_wins_only_within_its_bonus():
    bonus_m = ROBOT_TUNING.metre_w_opening * ROBOT_TUNING.metre_opening_cap_m
    near_small = cell_at(2.0, 1.0, opening_m=0.0)
    for extra_m, big_wins in ((bonus_m - 0.1, True), (bonus_m + 0.1, False)):
        far_big = cell_at(2.0 + extra_m, 1.0, opening_m=50.0)
        near_cost, far_cost = metre_totals([near_small, far_big])
        assert (far_cost < near_cost) == big_wins


def test_metre_cost_is_unchanged_by_a_far_frontier():
    costs = metre_totals([CELL_A, CELL_B])
    assert metre_totals([CELL_A, CELL_B, cell_at(50, 1)])[:2] == costs


def test_metre_cost_penalises_a_hop_shorter_than_the_reach():
    reach_m = ROBOT_TUNING.metre_min_reach_m
    hop, at_reach = metre_totals([cell_at(reach_m - 0.8, 1.0), cell_at(reach_m, 1.0)])
    assert hop > at_reach


def test_metre_cost_takes_a_short_hop_when_the_rest_is_far():
    hop, far = cell_at(0.9, 1.0), cell_at(12.0, 1.0)
    scored = score_cells([hop, far], [], METRE_SCORERS, is_metres=True)
    assert scored.best_xy() == hop.world_xy


def test_metre_cost_components_are_metres_and_sum_to_the_total():
    scored = score_cells([CELL_A, CELL_B], [], METRE_SCORERS, is_metres=True)
    components = scored.components(1)
    assert components["score_path_m"]["weighted"] == pytest.approx(7.0)
    weighted = [column["weighted"] for column in components.values()]
    assert sum(weighted) == pytest.approx(scored.totals[1])


def test_metre_cost_keeps_the_filters():
    info = MapInfo(width=4, height=4, resolution=RESOLUTION, origin_x=0.0, origin_y=0.0)
    filter_names = [
        [keep.__name__ for keep in build_registry(tuning, info, None).cell_filters]
        for tuning in (
            FrontierTuning(min_goal_dist_m=0.6),
            FrontierTuning(min_goal_dist_m=0.6, use_metre_cost=True),
        )
    ]
    assert filter_names[0] == filter_names[1]
    assert "keep_clearance_floor" in filter_names[1]


def test_metre_cost_decision_record_carries_the_opening_and_terms():
    algorithm = FrontierAlgorithm(
        FrontierParams(min_frontier_size=3, use_metre_cost=True)
    )
    pick = recorded_decision(room_ctx(), algorithm)["algorithm"]["candidates"][0]
    assert pick["opening_m"] > 0.0
    assert set(pick["components"]) == {
        "score_path_m",
        "score_short_reach_m",
        "score_opening_m",
    }


# --- replay ---


def test_live_replay_reproduces_the_recorded_pick():
    result = replay_record(recorded_decision(room_ctx()), live_goal)
    assert result.is_changed is False
    assert result.dist_change_m == pytest.approx(0.0)


def test_replay_all_reports_every_scorer():
    records = [
        recorded_decision(room_ctx()),
        recorded_decision(room_ctx(robot_xy=(2.4, 1.2))),
    ]
    summaries = {s.scorer: s for s in replay_all(records)}
    assert set(summaries) == {
        "live",
        "no_clearance",
        "no_clearance_bonus",
        "metre_cost",
        "path_distance",
    }
    assert summaries["path_distance"].no_path == 0
    assert summaries["live"].no_path is None
    assert summaries["live"].changed == 0
    assert all(s.decisions == 2 for s in summaries.values())


def test_replay_skips_records_without_frontier_tuning():
    record = recorded_decision(room_ctx())
    record["algorithm"] = {}
    assert all(s.decisions == 0 for s in replay_all([record]))


def test_metre_cost_replay_goal_is_nudged_toward_robot():
    record = recorded_decision(room_ctx())
    ctx = decode_context(record)
    goal = metre_cost_goal(ctx, FrontierParams(**record["algorithm"]["tuning"]))
    assert goal is not None
    assert math.dist(goal, ctx.robot_xy) > 0.0


# --- path distance and the clearance floor in replay (F30) ---


def two_room_record(is_door_open: bool) -> dict:
    tuning = FrontierParams(
        min_frontier_size=1,
        min_frontier_dist=0.0,
        frontier_buffer_cells=0,
        w_clearance=0.0,
    )
    return recorded_decision(two_room_ctx(is_door_open), FrontierAlgorithm(tuning))


def test_path_distance_replay_changes_a_through_wall_pick():
    result = replay_record(two_room_record(is_door_open=True), path_distance_goal)
    assert result.is_changed is True
    assert math.dist(result.replayed_xy, FRONTIER_B_XY) <= 1.5


def test_recorded_pick_behind_a_closed_wall_has_no_path():
    assert has_no_path(two_room_record(is_door_open=False)) is True
    assert has_no_path(two_room_record(is_door_open=True)) is False


def test_replay_counts_picks_with_no_path():
    records = [two_room_record(is_door_open=False), two_room_record(is_door_open=True)]
    summaries = {s.scorer: s for s in replay_all(records)}
    assert summaries["path_distance"].no_path == 1


def goal_clearance_m(ctx, goal_xy) -> float:
    """Clearance at the goal sent, which is where the floor is measured."""
    row, col = world_to_cell(goal_xy, ctx.map_info)
    clearance = clearance_field(ctx.map_data, ctx.map_info)
    return clearance[row * ctx.map_info.width + col] * ctx.map_info.resolution


def test_no_clearance_bonus_keeps_the_clearance_floor():
    ctx = room_ctx()
    # Aim the distance scorer at a doorway cell beside the jamb, 0.05 m from wall;
    # its goal, 0.3 m back, is 0.30 m from the wall, under a 0.37 m floor.
    jamb_cell = (60 // 2 - 8) * 60 + 5
    jamb_m = math.dist(cell_to_world(jamb_cell, ctx.map_info), ctx.robot_xy)
    frontier = FrontierParams(
        min_frontier_size=3,
        min_frontier_dist=0.0,
        frontier_buffer_cells=0,
        preferred_goal_distance=jamb_m - 0.3,
        clearance_margin_m=0.20,
    )
    floor_m = frontier.robot_radius + frontier.clearance_margin_m
    dropped = no_clearance_goal(ctx, frontier)
    kept = no_clearance_bonus_goal(ctx, frontier)
    assert goal_clearance_m(ctx, dropped) < floor_m
    assert goal_clearance_m(ctx, kept) >= floor_m


def test_record_from_before_path_distance_still_replays():
    (record,) = read_decisions(str(ROBOT_RUN))
    assert "use_path_distance" not in record["algorithm"]["tuning"]
    assert replay_record(record, live_goal).is_changed is False
    assert replay_record(record, path_distance_goal).replayed_xy is not None


def test_record_round_trips_path_lengths():
    tuning = FrontierParams(min_frontier_size=3, use_path_distance=True)
    record = recorded_decision(room_ctx(), FrontierAlgorithm(tuning))
    assert record["algorithm"]["path_m"] > 0.0
    assert all("path_m" in c for c in record["algorithm"]["candidates"])
    assert replay_record(record, live_goal).is_changed is False
