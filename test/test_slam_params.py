#!/usr/bin/env python3
# test_slam_params.py — checks on the real robot's slam_toolbox parameter file
# Author: Pito Salas and Claude Code
# Open Source Under MIT license
"""slam_toolbox must keep every scan that its first movement check lets through.

The first check passes a scan at sqrt(0.8) * minimum_travel_distance and restarts
its count there. The second wants the full distance or minimum_travel_heading of
turn. A scan that fails only the second is lost, and the robot must travel the
distance again before another is considered.
"""

import math
from pathlib import Path

import yaml

CONFIG_DIR = Path(__file__).parent.parent / "config"
FIRST_CHECK_FACTOR = math.sqrt(0.8)


def test_scan_passing_the_first_movement_check_is_kept_without_a_turn():
    param_file = CONFIG_DIR / "mapper_params_online_async.yaml"
    slam_params = yaml.safe_load(param_file.read_text())["slam_toolbox"][
        "ros__parameters"
    ]
    min_distance_m = slam_params["minimum_travel_distance"]
    travelled_m = FIRST_CHECK_FACTOR * min_distance_m
    turned_rad = 0.0

    is_kept = (
        turned_rad >= slam_params["minimum_travel_heading"]
        or travelled_m >= min_distance_m
    )

    assert is_kept
