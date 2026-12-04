#!/usr/bin/env python3
# test_nav2_params.py — checks on the explore Nav2 parameter files
# Author: Pito Salas and Claude Code
# Version: 4
# Created: 2026-12-01
# Updated: 2026-12-03
# Open Source Under MIT license
"""Every Nav2 server that publishes velocity must use the same message type.

The nav2 unit runs all servers in one process (F42), and one process cannot
publish two types on a topic: a server left on the Kilted default
(TwistStamped) fails to configure and Nav2 bringup aborts.
"""

import math
from pathlib import Path

import pytest
import yaml

CONFIG_DIR = Path(__file__).parent.parent / "config"
PARAM_FILES = ["nav2_params_explore_real.yaml", "nav2_params_explore_sim.yaml"]
VELOCITY_SERVERS = [
    "controller_server",
    "behavior_server",
    "velocity_smoother",
    "collision_monitor",
    "docking_server",
]


@pytest.mark.parametrize("param_file", PARAM_FILES)
@pytest.mark.parametrize("server", VELOCITY_SERVERS)
def test_velocity_servers_publish_unstamped(param_file: str, server: str):
    params = yaml.safe_load((CONFIG_DIR / param_file).read_text())
    assert params[server]["ros__parameters"]["enable_stamped_cmd_vel"] is False


# The body is an octagon inside a 0.32 m circle: its flat sides are this far out.
ROBOT_FLAT_RADIUS_M = 0.16 * math.cos(math.pi / 8)

EXPLORE_PARAM_FILES = [
    "nav2_params_explore_real.yaml",
    "nav2_params_explore_real_mini.yaml",
    "nav2_params_explore_sim.yaml",
]


@pytest.mark.parametrize("param_file", EXPLORE_PARAM_FILES)
def test_global_static_layer_clears_the_robot_footprint(param_file: str):
    # F46: without it a map error under the robot ends a run "Start occupied".
    params = yaml.safe_load((CONFIG_DIR / param_file).read_text())
    costmap = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert costmap["static_layer"]["footprint_clearing_enabled"] is True
    assert costmap["static_layer"]["restore_cleared_footprint"] is True


def test_real_explore_planner_prefers_open_floor():
    # Run wed03: at the upstream 1.0 the plan cut through a gap in clutter.
    params = yaml.safe_load((CONFIG_DIR / "nav2_params_explore_real.yaml").read_text())
    planner = params["planner_server"]["ros__parameters"]["GridBased"]
    assert planner["plugin"] == "nav2_smac_planner::SmacPlanner2D"
    assert planner["cost_travel_multiplier"] > 1.0


def test_real_collision_monitor_footprint_is_inside_the_costmap_footprint():
    # At equal radii the monitor parks the robot where it then refuses to back out.
    params = yaml.safe_load((CONFIG_DIR / "nav2_params_explore_real.yaml").read_text())
    approach = params["collision_monitor"]["ros__parameters"]["FootprintApproach"]
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    assert approach["type"] == "circle"
    assert "footprint_topic" not in approach
    assert approach["radius"] < local["robot_radius"]
    assert approach["radius"] < ROBOT_FLAT_RADIUS_M
