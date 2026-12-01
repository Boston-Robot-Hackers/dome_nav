#!/usr/bin/env python3
# test_decision_replay.py — ranked candidates and decision replay (F41)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-30
# Updated: 2026-11-30
# Open Source Under MIT license

import json
import math

import pytest
from explore_maps import room_ctx

from dome_nav.decision_record import decode_context, encode_decision
from dome_nav.decision_replay import (
    live_goal,
    metre_cost,
    metre_cost_goal,
    replay_all,
    replay_record,
)
from dome_nav.explore_context import MapInfo
from dome_nav.frontier_algorithm import FrontierAlgorithm, top_candidates
from dome_nav.frontier_explorer import (
    CellCtx,
    score_cells,
    score_clearance_bonus,
    score_distance_to_preferred,
    select_cell,
)
from dome_nav.frontier_params import FrontierParams, FrontierTuning
from dome_nav.hello_world_algorithm import HelloWorldAlgorithm

RESOLUTION = 0.05
INFO = MapInfo(width=1, height=1, resolution=RESOLUTION, origin_x=0.0, origin_y=0.0)
ROBOT_TUNING = FrontierTuning(preferred_goal_distance=2.0, goal_inset_m=0.3)


def cell_at(dist_m: float, clearance_m: float, y: float = 0.0) -> CellCtx:
    return CellCtx(
        world_xy=(dist_m, y),
        cell_index=0,
        dist_to_robot_m=dist_m,
        clearance_cells=clearance_m / RESOLUTION,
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


def test_metre_cost_prefers_the_near_frontier():
    assert metre_cost(CELL_A, 1.0) < metre_cost(CELL_B, 1.0)


def test_metre_cost_cluster_bonus_is_capped():
    capped = metre_cost(CELL_A, 2.0)
    assert metre_cost(CELL_A, 10.0) == pytest.approx(capped)
    assert metre_cost(CELL_A, 0.0) - capped == pytest.approx(1.0)


def test_metre_cost_ignores_far_frontiers():
    costs = [metre_cost(cell, 1.0) for cell in (CELL_A, CELL_B)]
    with_far = [metre_cost(cell, 1.0) for cell in (CELL_A, CELL_B, cell_at(50, 1))]
    assert with_far[:2] == costs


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
    assert set(summaries) == {"live", "no_clearance", "metre_cost"}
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
