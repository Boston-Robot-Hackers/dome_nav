#!/usr/bin/env python3
# frontier_params.py — frontier-algorithm-owned tuning params and ROS declaration
# Author: Pito Salas and Claude Code
# Version: 9
# Created: 2026-11-26
# Updated: 2026-12-18
# Open Source Under MIT license

from dataclasses import dataclass, fields

from dome_nav.explore_context import ExploreParams, tuning_field


@dataclass
class FrontierParams:
    """Frontier-only tuning, owned and self-declared by FrontierAlgorithm.

    Single source of truth (F34): declaration, read-back, and merge are driven
    by dataclasses.fields(), and FrontierTuning inherits this class — adding a
    field here auto-declares, auto-reads, and auto-merges with no other edits.
    """

    min_frontier_size: int = tuning_field(
        15,
        "Minimum cells in a frontier cluster to be a candidate",
        important=True,
        dynamic=False,
    )
    min_frontier_dist: float = tuning_field(
        1.3, "Minimum goal distance (m) from the robot", important=True, dynamic=False
    )
    max_frontier_dist: float = tuning_field(
        0.0, "Maximum goal distance (m); 0 = unlimited", important=True, dynamic=False
    )
    min_goal_dist_m: float = tuning_field(
        0.0,
        "Minimum distance (m) from the robot to the inset goal; 0 = off. "
        "Set above Nav2's xy_goal_tolerance",
        important=True,
        dynamic=False,
    )
    goal_inset_m: float = tuning_field(
        0.3,
        "Distance (m) to nudge the goal inward from the frontier cells",
        important=True,
        dynamic=False,
    )
    frontier_buffer_cells: int = tuning_field(
        2,
        "Known-cell rings inside the unknown boundary",
        important=False,
        dynamic=False,
    )
    use_novelty_scoring: bool = tuning_field(
        False,
        "Opt-in: adds the novelty scorer (F31 pipeline)",
        important=False,
        dynamic=True,
    )
    use_path_distance: bool = tuning_field(
        False,
        "Opt-in: path length replaces straight-line distance (F30)",
        important=False,
        dynamic=True,
    )
    # F31 scorer weights (all scorers normalized [0,1] per cycle, so comparable).
    w_distance: float = tuning_field(
        1.0,
        "Distance-to-preferred scorer weight",
        important=False,
        dynamic=True,
        min_value=0.0,
    )
    w_novelty: float = tuning_field(
        1.0,
        "Novelty scorer weight (only when use_novelty_scoring)",
        important=False,
        dynamic=True,
        min_value=0.0,
    )
    w_clearance: float = tuning_field(
        1.0,
        "Clearance scorer weight; 0 disables F31 clearance",
        important=True,
        dynamic=True,
        min_value=0.0,
    )
    robot_radius: float = tuning_field(
        0.17,
        "R_inscribed (m) for the clearance floor; match the Nav2 footprint",
        important=True,
        dynamic=False,
    )
    clearance_margin_m: float = tuning_field(
        0.05,
        "Clearance floor = robot_radius + this (m); keep small",
        important=True,
        dynamic=False,
    )
    preferred_goal_distance: float = tuning_field(
        1.0,
        "Preferred goal distance (m) from the robot; scorer pulls toward it",
        important=True,
        dynamic=True,
    )
    # F57: the metre cost. J = L + metre_w_reach * max(0, metre_min_reach_m - L)
    # - metre_w_opening * min(opening, metre_opening_cap_m), lowest wins.
    use_metre_cost: bool = tuning_field(
        False,
        "Pick by a cost in metres (path length, short-reach penalty, opening "
        "bonus); the weighted normalised scorers then play no part",
        important=True,
        dynamic=False,
    )
    metre_min_reach_m: float = tuning_field(
        1.5,
        "Metre cost: a frontier nearer than this (m) is penalised",
        important=False,
        dynamic=False,
        min_value=0.0,
    )
    metre_w_reach: float = tuning_field(
        2.0,
        "Metre cost: metres added per metre short of metre_min_reach_m",
        important=False,
        dynamic=False,
        min_value=0.0,
    )
    metre_opening_cap_m: float = tuning_field(
        10.0,
        "Metre cost: frontier length (m) beyond which the bonus stops growing",
        important=False,
        dynamic=False,
        min_value=0.0,
    )
    metre_w_opening: float = tuning_field(
        0.3,
        "Metre cost: metres taken off per metre of frontier length",
        important=False,
        dynamic=False,
        min_value=0.0,
    )
    # F47: look at settled edges before ending (process/02-doc/spec.md, Ending).
    # Off by default: on the robot 11 looks cost 300 s for about 2 m2 of map.
    look_pass: bool = tuning_field(
        False,
        "Before ending, stop near each settled edge so the lidar can look in",
        important=True,
        dynamic=False,
    )
    near_frontier_m: float = tuning_field(
        0.0,
        "Before ending, stop at a spot within this distance (m) of each usable "
        "frontier no goal reaches, where the lidar can see it; 0 = off. "
        "look_pass, which covers more, replaces it",
        important=True,
        dynamic=False,
        min_value=0.0,
    )
    look_max_count: int = tuning_field(
        15,
        "Most looks per session",
        important=False,
        dynamic=False,
    )
    look_max_s: float = tuning_field(
        300.0,
        "Most seconds from the first look to the last one started, per session",
        important=False,
        dynamic=False,
        min_value=0.0,
    )
    look_on_the_way_m: float = tuning_field(
        0.0,
        "Look at a settled edge whose look point is within this path length (m) "
        "before the next normal goal; 0 = off",
        important=False,
        dynamic=False,
        min_value=0.0,
    )


@dataclass
class FrontierTuning(FrontierParams):
    """FrontierParams plus the shared ExploreParams fields, merged per tick.

    Inherits FrontierParams so a new frontier knob appears here with zero
    edits (TF34 T01); merge_tuning overlays the two shared fields explicitly.
    """

    blacklist_radius: float = 0.5
    max_explore_radius: float = 0.0


def merge_tuning(shared: ExploreParams, frontier: FrontierParams) -> FrontierTuning:
    """Merge shared and frontier params into one per-tick FrontierTuning.

    Enforces blacklist_radius > goal_inset_m at this boundary. A cell's goal lies
    goal_inset_m from it toward the robot, so the goal shifts as the robot moves;
    a radius at or below the inset would let a failed cell back in too easily.
    """
    if shared.blacklist_radius <= frontier.goal_inset_m:
        raise ValueError(
            f"blacklist_radius ({shared.blacklist_radius}) must exceed "
            f"goal_inset_m ({frontier.goal_inset_m}): a cell's goal shifts by "
            "about the inset as the robot moves."
        )
    return FrontierTuning(
        **{
            field_def.name: getattr(frontier, field_def.name)
            for field_def in fields(frontier)
        },
        blacklist_radius=shared.blacklist_radius,
        max_explore_radius=shared.max_explore_radius,
    )
