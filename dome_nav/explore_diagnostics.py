#!/usr/bin/env python3
# explore_diagnostics.py — pure formatters for frontier exhaustion/cluster dumps
# Author: Pito Salas and Claude Code
# Version: 3
# Created: 2026-11-26
# Updated: 2026-12-13
# Open Source Under MIT license

import math

from dome_nav.explore_context import MapInfo
from dome_nav.frontier_explorer import cell_to_world, nudge_toward_robot
from dome_nav.frontier_params import FrontierTuning

XY = tuple[float, float]
SEP = "=" * 60


def cluster_centroid(cluster: list[int], info: MapInfo) -> XY:
    xs = [cell_to_world(idx, info)[0] for idx in cluster]
    ys = [cell_to_world(idx, info)[1] for idx in cluster]
    return (sum(xs) / len(xs), sum(ys) / len(ys))


def format_frontier_exhaustion(
    clusters: list[list[int]],
    info: MapInfo,
    robot_xy: XY,
    params: FrontierTuning,
    blacklist: set[XY],
    patience: int,
) -> str:
    lines = [
        SEP,
        f"FRONTIER EXHAUSTION — {len(clusters)} raw clusters, patience={patience}",
        f"  filters: min_size={params.min_frontier_size}"
        f"  min_dist={params.min_frontier_dist}m"
        f"  max_dist={params.max_frontier_dist}m"
        f"  blacklisted={len(blacklist)}",
        f"  robot_xy: {robot_xy}",
        "",
    ]
    if not clusters:
        lines.append("  (no clusters)")
    else:
        for i, cl in enumerate(clusters):
            lines.append(
                exhaustion_cluster_line(i, cl, info, robot_xy, params, blacklist)
            )
    lines.append(SEP)
    return "\n".join(lines)


def exhaustion_cluster_line(
    i: int,
    cl: list[int],
    info: MapInfo,
    robot_xy: XY,
    params: FrontierTuning,
    blacklist: set[XY],
) -> str:
    br = params.blacklist_radius
    cx, cy = cluster_centroid(cl, info)
    centroid_dist = math.dist((cx, cy), robot_xy)
    cell_dists = [
        math.dist(cell_to_world(idx, info), robot_xy)
        for idx in cl
        if not any(
            math.dist(
                nudge_toward_robot(
                    cell_to_world(idx, info), robot_xy, params.goal_inset_m
                ),
                bl,
            )
            < br
            for bl in blacklist
        )
    ]
    min_cell_dist = min(cell_dists, default=float("inf"))
    min_str = "inf" if min_cell_dist == float("inf") else f"{min_cell_dist:.2f}m"
    status = exhaustion_reason(len(cl), min_cell_dist, params)
    return (
        f"  [{i:2d}] centroid=({cx:.2f},{cy:.2f})  size={len(cl):4d}"
        f"  centroid_dist={centroid_dist:.2f}m  nearest_cell={min_str}  {status}"
    )


def exhaustion_reason(size: int, min_cell_dist: float, params: FrontierTuning) -> str:
    reasons = []
    if size < params.min_frontier_size:
        reasons.append(f"too_small({size}<{params.min_frontier_size})")
    if min_cell_dist == float("inf"):
        reasons.append("all_blacklisted")
    elif params.min_frontier_dist > 0 and min_cell_dist < params.min_frontier_dist:
        reasons.append(f"too_close({min_cell_dist:.2f}<{params.min_frontier_dist})")
    elif params.max_frontier_dist > 0 and min_cell_dist > params.max_frontier_dist:
        reasons.append(f"too_far({min_cell_dist:.2f}>{params.max_frontier_dist})")
    return "SKIP:" + ",".join(reasons) if reasons else "OK"


def format_cluster_summary(clusters: list[list[int]], info: MapInfo | None) -> str:
    """Frontier-owned block for the failure dump: the available raw clusters."""
    lines = [f"  frontiers: {len(clusters)} clusters available"]
    for i, cl in enumerate(clusters[:10]):
        if info is not None and cl:
            cx, cy = cluster_centroid(cl, info)
            lines.append(f"    [{i}] centroid=({cx:.2f},{cy:.2f}) size={len(cl)}")
        else:
            lines.append(f"    [{i}] size={len(cl)} (no map info)")
    if len(clusters) > 10:
        lines.append(f"    ... and {len(clusters) - 10} more")
    return "\n".join(lines)
