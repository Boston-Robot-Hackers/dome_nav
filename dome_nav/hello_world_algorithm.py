#!/usr/bin/env python3
# hello_world_algorithm.py — minimal reference exploration algorithm
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-26
# Updated: 2026-11-26
# Open Source Under MIT license

# Minimal reference algorithm and template for writing a new one. Only next_goal
# is required (see explore_context.py); the optional viz/diag hooks are omitted.
# tuning_cls + apply_params let the node declare its one ROS param for it.

from dataclasses import dataclass

from dome_nav.explore_context import ExplorationContext, GoalDecision, tuning_field


@dataclass
class HelloParams:
    preferred_goal_distance: float = tuning_field(
        1.0,
        "Step (m) straight ahead of the robot for the one goal",
        important=False,
        dynamic=False,
    )


class HelloWorldAlgorithm:
    """Emits ONE goal a step ahead of the robot (map +x), then done. Ignores the map."""

    tuning_cls = HelloParams

    def __init__(self):
        self.emitted = False
        # Own step distance (F34 T03): preferred_goal_distance moved to
        # FrontierParams, so this algorithm no longer reads it off ctx.params.
        self.step_distance_m = HelloParams().preferred_goal_distance

    def apply_params(self, params: HelloParams):
        self.step_distance_m = params.preferred_goal_distance

    def next_goal(self, ctx: ExplorationContext) -> GoalDecision:
        if self.emitted:
            return GoalDecision.done()
        self.emitted = True
        # step_distance_m metres straight ahead; heading ignored.
        rx, ry = ctx.robot_xy
        return GoalDecision.new_goal((rx + self.step_distance_m, ry))
