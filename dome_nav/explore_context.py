#!/usr/bin/env python3
# explore_context.py — data types and protocol for pluggable exploration algorithms
# Author: Pito Salas and Claude Code
# Version: 7
# Created: 2026-11-26
# Updated: 2026-12-15
# Open Source Under MIT license

from collections.abc import Sequence
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Protocol


def tuning_field(
    default,
    desc: str,
    important: bool,
    dynamic: bool,
    min_value: float | None = None,
):
    """One tunable field: default value plus its ROS declaration metadata.

    ros_description becomes the ParameterDescriptor (ros2 param describe); units
    are stated in the text. ros_important / ros_dynamic are documentation-only
    markers for docs and tuning tooling — nothing reads them in code yet, and
    today every param is read once at startup (dynamic = intended mid-run lever
    once a parameter-event callback lands). ros_min adds a FloatingPointRange so
    ROS itself rejects out-of-range values.
    """
    metadata = {
        "ros_description": desc,
        "ros_important": important,
        "ros_dynamic": dynamic,
    }
    if min_value is not None:
        metadata["ros_min"] = min_value
    return field(default=default, metadata=metadata)


@dataclass
class MapInfo:
    """Occupancy-grid geometry; lives in the shared contract module, not a strategy."""

    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float


class GoalOutcome(Enum):
    """Names why next_goal returned no goal, so the node needn't peek at internals."""

    NEW_GOAL = auto()
    NO_TARGETS_BLOCKED = auto()  # targets exist but all filtered/blacklisted
    EXPLORED_DONE = auto()  # algorithm finished — end the session


@dataclass(frozen=True)
class GoalDecision:
    outcome: GoalOutcome
    xy: tuple[float, float] | None = None
    is_settled: bool = False  # blocked, and no later tick could free a goal

    @classmethod
    def new_goal(cls, xy: tuple[float, float]) -> "GoalDecision":
        return cls(GoalOutcome.NEW_GOAL, xy)

    @classmethod
    def blocked(cls, is_settled: bool = False) -> "GoalDecision":
        return cls(GoalOutcome.NO_TARGETS_BLOCKED, is_settled=is_settled)

    @classmethod
    def done(cls) -> "GoalDecision":
        return cls(GoalOutcome.EXPLORED_DONE)


@dataclass
class ExploreParams:
    """Shared/session tuning the node owns.

    Ownership rule (F34 T03): a field is shared iff the node itself reads it for
    its own policy — radius gating (max_explore_radius) or blacklist reselection
    (blacklist_radius). Tuning only an algorithm's scorer reads lives in that
    algorithm (e.g. frontier_params.FrontierParams.preferred_goal_distance).
    Declared on the node via ros_params.declare_dataclass_params; adding a field
    here auto-declares and auto-reads with no node edits.
    """

    max_explore_radius: float = tuning_field(
        0.0,
        "Maximum exploration radius (m) from the start pose; 0 = unlimited",
        important=True,
        dynamic=False,
    )
    blacklist_radius: float = tuning_field(
        0.5,
        "Radius (m) around a failed goal suppressed from reselection; "
        "must exceed goal_inset_m",
        important=True,
        dynamic=False,
    )


@dataclass
class ExploreContext:
    """Read-only view; the node passes the OccupancyGrid's array.array uncopied."""

    map_data: Sequence[int]
    map_info: MapInfo
    robot_xy: tuple[float, float]
    blacklist: set[tuple[float, float]]
    start_xy: tuple[float, float] | None
    params: ExploreParams


@dataclass
class RenderContext:
    """Session state handed to an algorithm's optional viz/diagnostic hooks.

    The node reads only marker_spec's MarkerSpec and frontier_count's int; other
    hook results pass through to logs and telemetry unread.
    """

    is_exploring: bool
    map_info: MapInfo | None
    robot_xy: tuple[float, float] | None
    blacklist: set[tuple[float, float]]
    goal_xy: tuple[float, float] | None
    params: ExploreParams
    patience: int  # node's no-target debounce threshold, for report labels


@dataclass
class MarkerSpec:
    """Plain-data picture of the exploration state for the node's viz adapter.

    Points are world metres; the node turns this into RViz markers.
    """

    is_exploring: bool
    frontier_points: list[tuple[float, float]]
    blacklist_points: list[tuple[float, float]]
    goal_xy: tuple[float, float] | None


# The optional ExploreAlgorithm hooks. The node calls them by name and refuses
# any name not listed, so a misspelt hook raises instead of doing nothing.
OPTIONAL_HOOKS = frozenset(
    {
        "marker_spec",
        "frontier_count",
        "exhaustion_report",
        "failure_report",
        "telemetry_extra",
        "session_params",
        "decision_record",
        "goal_path_m",
        "is_goal_reachable",
        "frontiers_left",
        "start_session",
    }
)


class ExploreAlgorithm(Protocol):
    """Pluggable exploration strategy contract; free of ROS imports.

    next_goal is the only required method. These optional hooks (OPTIONAL_HOOKS)
    are called via getattr; a plugin omits any it doesn't need:
        marker_spec(rc) -> MarkerSpec | None
        frontier_count(rc) -> int   (feeds ExploreArea feedback)
        exhaustion_report(rc) -> str | None
        failure_report(rc) -> str | None
        telemetry_extra() -> dict
        session_params() -> dict
        decision_record() -> dict   (why the last goal was picked; F41)
        goal_path_m() -> float | None   (path length to the last goal)
        is_goal_reachable(ctx, goal_xy) -> bool   (asked once per new map)
        frontiers_left() -> int | None   (not reached, for the session's end)
        start_session()   (forget per-session state)
    Tuning params are declared by the node, not the algorithm: an algorithm with
    params sets a `tuning_cls` dataclass attribute (fields built with
    tuning_field) and implements apply_params(params) to receive the values.
    """

    def next_goal(self, ctx: ExploreContext) -> GoalDecision: ...
