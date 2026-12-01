#!/usr/bin/env python3
# test_ros_params.py — ROS-side param declaration from tuning dataclasses (F39)
# Author: Pito Salas and Claude Code
# Version: 3
# Created: 2026-11-26
# Updated: 2026-12-01
# Open Source Under MIT license

from dataclasses import field, fields, make_dataclass
from types import SimpleNamespace

import pytest

from dome_nav.explore_context import ExploreParams
from dome_nav.frontier_params import FrontierParams
from dome_nav.hello_world_algorithm import HelloParams
from dome_nav.ros_params import declare_dataclass_params


class FakeNode:
    """Minimal declare/get node: records declarations, serves the default back."""

    def __init__(self):
        self.declared = {}  # name -> (default, descriptor)

    def declare_parameter(self, name, default, descriptor=None):
        self.declared[name] = (default, descriptor)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.declared[name][0])


# --- declare/read round-trip ---


def test_declare_round_trips_every_field():
    node = FakeNode()
    params = declare_dataclass_params(node, FrontierParams)
    assert params == FrontierParams()
    assert set(node.declared) == {fd.name for fd in fields(FrontierParams)}


def test_shared_params_round_trip_through_generic_declare():
    # The node's shared ExploreParams use the same machinery as the frontier side.
    node = FakeNode()
    params = declare_dataclass_params(node, ExploreParams)
    assert params == ExploreParams()
    assert set(node.declared) == {fd.name for fd in fields(ExploreParams)}


def test_descriptions_reach_the_descriptor():
    node = FakeNode()
    declare_dataclass_params(node, FrontierParams)
    for name, (_, descriptor) in node.declared.items():
        assert descriptor.description.strip(), name


def test_scorer_weights_reject_negatives_via_declared_range():
    node = FakeNode()
    declare_dataclass_params(node, FrontierParams)
    for name in ("w_distance", "w_novelty", "w_clearance"):
        (r,) = node.declared[name][1].floating_point_range
        assert r.from_value == 0.0
        assert r.to_value == float("inf")
    # Non-weight fields carry no range.
    assert not node.declared["min_frontier_size"][1].floating_point_range
    assert not node.declared["use_novelty_scoring"][1].floating_point_range
    assert node.declared["use_path_distance"][0] is False


def test_declare_rejects_non_scalar_field_type():
    bad = make_dataclass(
        "BadParams",
        [("xs", list, field(default_factory=list))],
    )
    with pytest.raises(TypeError, match="xs"):
        declare_dataclass_params(FakeNode(), bad)


# --- zero-edit proof: a subclassed temp field declares and reads back ---


def test_new_field_round_trips_with_zero_edits():
    temp_params = make_dataclass(
        "TempParams",
        [
            (
                "temp_knob",
                float,
                field(
                    default=0.5,
                    metadata={
                        "ros_description": "temporary knob proving zero-edit declaration",
                        "ros_important": False,
                        "ros_dynamic": False,
                    },
                ),
            )
        ],
        bases=(FrontierParams,),
    )
    node = FakeNode()
    params = declare_dataclass_params(node, temp_params)
    assert params.temp_knob == 0.5
    assert params.min_frontier_size == 15
    assert "temp_knob" in node.declared


def test_hello_params_round_trip():
    node = FakeNode()
    params = declare_dataclass_params(node, HelloParams)
    assert params == HelloParams()
    assert set(node.declared) == {"preferred_goal_distance"}
