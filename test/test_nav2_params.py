#!/usr/bin/env python3
# test_nav2_params.py — checks on the explore Nav2 parameter files
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-01
# Updated: 2026-12-01
# Open Source Under MIT license
"""Every Nav2 server that publishes velocity must use the same message type.

The nav2 unit runs all servers in one process (F42), and one process cannot
publish two types on a topic: a server left on the Kilted default
(TwistStamped) fails to configure and Nav2 bringup aborts.
"""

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
