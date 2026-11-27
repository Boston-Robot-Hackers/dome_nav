#!/usr/bin/env python3
# test_hello_world_algorithm.py — unit tests for HelloWorldAlgorithm (pure Python)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-26
# Updated: 2026-11-26
# Open Source Under MIT license

from dome_nav.explore_context import (
    ExplorationContext,
    ExploreParams,
    GoalOutcome,
)
from dome_nav.frontier_explorer import MapInfo
from dome_nav.hello_world_algorithm import HelloParams, HelloWorldAlgorithm


def make_ctx(robot_xy=(0.0, 0.0)):
    return ExplorationContext(
        map_data=[],
        map_info=MapInfo(width=0, height=0, resolution=1.0, origin_x=0.0, origin_y=0.0),
        robot_xy=robot_xy,
        blacklist=set(),
        start_xy=None,
        params=ExploreParams(),
    )


# --- first call: NEW_GOAL one step ahead in map +x ---


def test_first_call_new_goal():
    # step_distance_m is the algorithm's own param (F34 T03), not off ctx.params.
    algo = HelloWorldAlgorithm()
    algo.step_distance_m = 1.5
    decision = algo.next_goal(make_ctx(robot_xy=(2.0, 5.0)))
    assert decision.outcome is GoalOutcome.NEW_GOAL
    assert decision.xy == (3.5, 5.0)


# --- second call: EXPLORED_DONE immediately, no NO_TARGET_PATIENCE wait ---


def test_second_call_done():
    algo = HelloWorldAlgorithm()
    algo.next_goal(make_ctx())
    decision = algo.next_goal(make_ctx())
    assert decision.outcome is GoalOutcome.EXPLORED_DONE
    assert decision.xy is None


def test_stays_done_after_completion():
    algo = HelloWorldAlgorithm()
    algo.next_goal(make_ctx())
    for _ in range(3):
        assert algo.next_goal(make_ctx()).outcome is GoalOutcome.EXPLORED_DONE


def test_apply_params_sets_step_distance():
    algo = HelloWorldAlgorithm()
    algo.apply_params(HelloParams(preferred_goal_distance=2.5))
    decision = algo.next_goal(make_ctx(robot_xy=(1.0, 1.0)))
    assert decision.xy == (3.5, 1.0)
    assert HelloWorldAlgorithm.tuning_cls is HelloParams
