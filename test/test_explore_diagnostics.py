#!/usr/bin/env python3
# test_explore_diagnostics.py — pure tests for extracted diagnostic formatters
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-11-26
# Updated: 2026-11-30
# Open Source Under MIT license

from dome_nav.frontier_params import FrontierTuning
from dome_nav.explore_diagnostics import (
    cluster_centroid,
    exhaustion_reason,
    format_cluster_summary,
    format_frontier_exhaustion,
)
from dome_nav.frontier_explorer import MapInfo


# The diagnostics formatters take the combined FrontierTuning (F23 T03). Build one
# with geometry-friendly filter defaults; override the frontier fields per test.
def tuning(
    min_frontier_size: int = 1,
    min_frontier_dist: float = 0.0,
    max_frontier_dist: float = 0.0,
) -> FrontierTuning:
    return FrontierTuning(
        min_frontier_size=min_frontier_size,
        blacklist_radius=0.5,
        min_frontier_dist=min_frontier_dist,
        max_frontier_dist=max_frontier_dist,
        goal_inset_m=0.3,
        max_explore_radius=0.0,
        preferred_goal_distance=1.0,
        frontier_buffer_cells=2,
        use_novelty_scoring=False,
        w_distance=1.0,
        w_novelty=1.0,
        w_clearance=0.0,
        robot_radius=0.17,
        clearance_margin_m=0.05,
    )


def make_info(width=10, height=10, res=1.0):
    return MapInfo(
        width=width, height=height, resolution=res, origin_x=0.0, origin_y=0.0
    )


def test_cluster_centroid_averages_cells():
    info = make_info()
    # cells 0 and 2 → world x=0.5 and 2.5 → centroid x=1.5, y=0.5
    cx, cy = cluster_centroid([0, 2], info)
    assert abs(cx - 1.5) < 1e-6
    assert abs(cy - 0.5) < 1e-6


def test_exhaustion_reason_too_small():
    params = tuning(min_frontier_size=10, min_frontier_dist=0.0)
    assert "too_small" in exhaustion_reason(3, 5.0, params)


def test_exhaustion_reason_all_blacklisted():
    params = tuning(min_frontier_size=1)
    assert "all_blacklisted" in exhaustion_reason(5, float("inf"), params)


def test_exhaustion_reason_ok():
    params = tuning(min_frontier_size=1, min_frontier_dist=0.0, max_frontier_dist=0.0)
    assert exhaustion_reason(5, 2.0, params) == "OK"


def test_format_frontier_exhaustion_returns_string():
    info = make_info()
    params = tuning(min_frontier_size=1)
    out = format_frontier_exhaustion([[0, 1, 2]], info, (0.0, 0.0), params, set(), 14)
    assert "FRONTIER EXHAUSTION" in out
    assert "patience=14" in out


def test_format_cluster_summary_lists_clusters():
    info = make_info()
    out = format_cluster_summary([[0, 1, 2]], info)
    assert "frontiers: 1 clusters available" in out
    assert "size=3" in out
