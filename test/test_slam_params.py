#!/usr/bin/env python3
# test_slam_params.py — checks on the real robot's slam_toolbox parameter file
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-16
# Updated: 2026-12-16
# Open Source Under MIT license
"""Settings of slam_toolbox that cost a run on the robot when they were wrong.

It must keep every scan that its first movement check lets through. The first check passes a scan at sqrt(0.8) * minimum_travel_distance and restarts
its count there. The second wants the full distance or minimum_travel_heading of
turn. A scan that fails only the second is lost, and the robot must travel the
distance again before another is considered.

Loop closing must stay off until its matching is stricter: on the `firstfloor2`
run it took one room for the next and moved the robot 2.5 m.
"""

import math
from pathlib import Path

import yaml

CONFIG_DIR = Path(__file__).parent.parent / "config"
FIRST_CHECK_FACTOR = math.sqrt(0.8)


def real_slam_params() -> dict:
    param_file = CONFIG_DIR / "mapper_params_online_async.yaml"
    return yaml.safe_load(param_file.read_text())["slam_toolbox"]["ros__parameters"]


def test_scan_passing_the_first_movement_check_is_kept_without_a_turn():
    slam_params = real_slam_params()
    min_distance_m = slam_params["minimum_travel_distance"]
    travelled_m = FIRST_CHECK_FACTOR * min_distance_m
    turned_rad = 0.0

    is_kept = (
        turned_rad >= slam_params["minimum_travel_heading"]
        or travelled_m >= min_distance_m
    )

    assert is_kept


def test_loop_closing_cannot_fold_one_room_onto_another():
    assert real_slam_params()["do_loop_closing"] is False
