#!/usr/bin/env python3
# test_costmap_diagnostics.py — costmap reads and the nav-failure dump (ROS side)
# Author: Pito Salas and Claude Code
# Version: 4
# Created: 2026-11-26
# Updated: 2026-12-17
# Open Source Under MIT license

import pytest
from nav_msgs.msg import OccupancyGrid

from dome_nav.costmap_diagnostics import (
    costmap_cell_cost,
    costmap_radius_costs,
    format_failure_diagnostics,
)


def make_costmap(width=5, height=5, res=1.0, fill=0):
    cm = OccupancyGrid()
    cm.info.width = width
    cm.info.height = height
    cm.info.resolution = res
    cm.info.origin.position.x = 0.0
    cm.info.origin.position.y = 0.0
    cm.data = [fill] * (width * height)
    return cm


def test_costmap_cell_cost_none_when_no_map():
    assert costmap_cell_cost(None, (0.0, 0.0)) is None


def test_costmap_cell_cost_none_when_out_of_bounds():
    cm = make_costmap()
    assert costmap_cell_cost(cm, (99.0, 99.0)) is None


@pytest.mark.parametrize("xy", [(-0.5, 2.5), (2.5, -0.5)])
def test_costmap_cell_cost_none_just_outside_the_low_edges(xy):
    cm = make_costmap()
    assert costmap_cell_cost(cm, xy) is None


def test_costmap_cell_cost_reads_value():
    cm = make_costmap(fill=100)
    assert costmap_cell_cost(cm, (2.5, 2.5)) == 100


def test_costmap_radius_costs_na_when_no_map():
    assert costmap_radius_costs(None, (0.0, 0.0)) == "n/a"


def test_costmap_radius_negative_renders_unknown():
    # OccupancyGrid data is int8; -1 is the reachable "unknown" value.
    cm = make_costmap(fill=-1)
    assert "???" in costmap_radius_costs(cm, (2.5, 2.5), radius_cells=1)


def test_costmap_radius_lethal_renders_xxx():
    # Scaled OccupancyGrid: lethal is 100 (Nav2 translates raw 254 -> 100). XXX must
    # fire on 100, not the raw 254 — regression for the wrong-scale diagnostics bug.
    cm = make_costmap(fill=100)
    assert "XXX" in costmap_radius_costs(cm, (2.5, 2.5), radius_cells=1)


def test_failure_diagnostics_legend_uses_scaled_values():
    cm = make_costmap(fill=100)
    out = format_failure_diagnostics(
        (2.5, 2.5),
        (2.5, 2.5),
        "aborted",
        1.0,
        1,
        cm,
        None,
        set(),
    )
    assert "lethal=100 inscribed=99 unknown=-1" in out


def test_format_failure_diagnostics_returns_string():
    out = format_failure_diagnostics(
        (1.0, 1.0),
        (0.0, 0.0),
        "aborted",
        12.0,
        3,
        None,
        None,
        set(),
        nav2_error_code=205,
    )
    assert "NAV FAILURE" in out
    assert "PLAN/START_OCCUPIED" in out


def test_format_failure_diagnostics_appends_algorithm_report():
    out = format_failure_diagnostics(
        (1.0, 1.0),
        (0.0, 0.0),
        "aborted",
        12.0,
        3,
        None,
        None,
        set(),
        algorithm_report="  frontiers: 2 clusters available",
    )
    assert "frontiers: 2 clusters available" in out


def test_failure_diagnostics_points_at_explore_area_not_intent():
    # Regression for I25: the dump advised a dead /intent "exploration_resume".
    out = format_failure_diagnostics(
        (1.0, 1.0), (0.0, 0.0), "aborted", 12.0, 3, None, None, set()
    )
    assert "/explore_area" in out
    assert "dome_nav_msgs/action/ExploreArea" in out
    assert "/intent" not in out
    assert "exploration_resume" not in out
