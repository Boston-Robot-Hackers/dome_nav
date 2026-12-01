#!/usr/bin/env python3
# test_frontier_params.py — TF34 T01: fields()-driven metadata + merge dedup (pure)
# Author: Pito Salas and Claude Code
# Version: 3
# Created: 2026-11-26
# Updated: 2026-12-01
# Open Source Under MIT license

from dataclasses import fields

import pytest

from dome_nav.explore_context import ExploreParams
from dome_nav.frontier_params import FrontierParams, FrontierTuning, merge_tuning


def test_every_field_carries_ros_metadata():
    # Doc surface can't silently rot: description + both doc-only flags required.
    for params_cls in (ExploreParams, FrontierParams):
        for fd in fields(params_cls):
            desc = fd.metadata.get("ros_description")
            assert isinstance(desc, str) and desc.strip(), fd.name
            assert isinstance(fd.metadata.get("ros_important"), bool), fd.name
            assert isinstance(fd.metadata.get("ros_dynamic"), bool), fd.name


# --- merge: pass-through is fields()-driven, shared fields overlaid ---


def test_tuning_fields_are_frontier_plus_shared_overlay():
    # The structural proof that a new FrontierParams field flows into
    # FrontierTuning and merge_tuning with zero edits outside the dataclass.
    frontier_names = {fd.name for fd in fields(FrontierParams)}
    tuning_names = {fd.name for fd in fields(FrontierTuning)}
    assert tuning_names == frontier_names | {
        "blacklist_radius",
        "max_explore_radius",
    }


def test_merge_tuning_matches_handwritten_reference():
    # Field-for-field fixture: the fields()-driven merge must produce exactly
    # what the pre-refactor hand-listed merge produced (override case).
    shared = ExploreParams(
        max_explore_radius=3.0,
        blacklist_radius=0.6,
    )
    frontier = FrontierParams(
        min_frontier_size=7,
        min_frontier_dist=0.4,
        max_frontier_dist=9.0,
        goal_inset_m=0.25,
        frontier_buffer_cells=3,
        use_novelty_scoring=True,
        use_path_distance=True,
        w_distance=2.0,
        w_novelty=3.0,
        w_clearance=4.0,
        robot_radius=0.2,
        clearance_margin_m=0.07,
        preferred_goal_distance=2.0,
    )
    tuning = merge_tuning(shared, frontier)
    assert tuning.min_frontier_size == 7
    assert tuning.min_frontier_dist == 0.4
    assert tuning.max_frontier_dist == 9.0
    assert tuning.goal_inset_m == 0.25
    assert tuning.frontier_buffer_cells == 3
    assert tuning.use_novelty_scoring is True
    assert tuning.use_path_distance is True
    assert tuning.w_distance == 2.0
    assert tuning.w_novelty == 3.0
    assert tuning.w_clearance == 4.0
    assert tuning.robot_radius == 0.2
    assert tuning.clearance_margin_m == 0.07
    assert tuning.blacklist_radius == 0.6
    assert tuning.max_explore_radius == 3.0
    assert tuning.preferred_goal_distance == 2.0


def test_merge_tuning_defaults_match_frontier_params():
    tuning = merge_tuning(ExploreParams(), FrontierParams())
    for fd in fields(FrontierParams):
        assert getattr(tuning, fd.name) == getattr(FrontierParams(), fd.name)


def test_path_distance_is_off_by_default():
    assert FrontierParams().use_path_distance is False


def test_merge_tuning_rejects_out_of_bounds_radius_override():
    # T02 regression: a blacklist_radius override at or below goal_inset_m must
    # still trip the boundary validation (exclusion would reselect every tick).
    with pytest.raises(ValueError, match="blacklist_radius"):
        merge_tuning(ExploreParams(blacklist_radius=0.2), FrontierParams())
