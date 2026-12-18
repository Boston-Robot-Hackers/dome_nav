#!/usr/bin/env python3
"""TF57.1: per decision, the live pick against metre-cost picks under several constants."""
import glob, math, os, sys
sys.path.insert(0, os.path.expanduser("~/ros2_ws/src/dome_nav"))
from dome_nav.decision_record import read_decisions, decode_context
from dome_nav.frontier_explorer import (build_registry, cell_contexts, clearance_field,
    find_frontier_clusters, robot_path_field)
from dome_nav.frontier_params import FrontierParams, merge_tuning

VARIANTS = {  # name: (c_ref, w_c, g_cap, w_g)
    "note": (0.4, 1.0, 2.0, 0.5),
    "L only": (0.4, 0.0, 2.0, 0.0),
    "no clr": (0.4, 0.0, 2.0, 0.5),
    "cref.6": (0.6, 1.0, 2.0, 0.5),
    "cref.8": (0.8, 1.0, 2.0, 0.5),
    "g x1": (0.4, 0.0, 2.0, 1.0),
}
LONG_M, NEAR_M = 4.0, 2.0

def cells_of(record):
    ctx = decode_context(record)
    tuning = merge_tuning(ctx.params, FrontierParams(**record["algorithm"]["tuning"]))
    registry = build_registry(tuning, ctx.map_info, ctx.start_xy)
    clearance = clearance_field(ctx.map_data, ctx.map_info)
    field = None
    if tuning.use_path_distance:
        field = robot_path_field(ctx.map_data, ctx.map_info, ctx.robot_xy, clearance, tuning.robot_radius)
    res = ctx.map_info.resolution
    out = []
    for cluster in find_frontier_clusters(ctx.map_data, ctx.map_info, tuning.frontier_buffer_cells):
        for cell in cell_contexts([cluster], ctx.map_data, ctx.map_info, ctx.robot_xy, tuning,
                                  ctx.blacklist, ctx.start_xy, registry.cluster_filters, clearance, field):
            if all(keep(cell) for keep in registry.cell_filters):
                out.append((cell.dist_to_robot_m, cell.clearance_cells * res, len(cluster) * res,
                            cell.goal_world_xy, cell.goal_clearance_cells * res))
    return out, field is not None

def cost(cell, variant):
    c_ref, w_c, g_cap, w_g = variant
    return cell[0] + w_c * max(0.0, c_ref - cell[1]) - w_g * min(cell[2], g_cap)

detail = "--detail" in sys.argv
runs = [a for a in sys.argv[1:] if not a.startswith("--")]
total = {name: [0, 0.0] for name in ["live", *VARIANTS]}
total_n = 0
print(f"{'run':<12}{'n':>3} | {'live':>10} | " + " | ".join(f"{n:>10}" for n in VARIANTS) + "   (long picks / mean L m)")
for run in runs:
    path = glob.glob(os.path.expanduser(f"~/.dome/telemetry/explore-*-{run}.decisions.jsonl"))[0]
    stats = {name: [0, 0.0] for name in total}
    n = 0
    for record in read_decisions(path):
        if "tuning" not in record["algorithm"]:
            continue
        cells, has_field = cells_of(record)
        if not cells:
            continue
        rec = tuple(record["goal_xy"])
        live = min(cells, key=lambda cell: math.dist(cell[3], rec))
        if math.dist(live[3], rec) > 0.06:
            continue  # the recorded goal is not among the cells (a look, or a mismatch)
        n += 1
        nearest = min(cell[0] for cell in cells)
        picks = {"live": live}
        for name, variant in VARIANTS.items():
            picks[name] = min(cells, key=lambda cell: cost(cell, variant))
        for name, pick in picks.items():
            stats[name][0] += pick[0] > LONG_M and nearest <= NEAR_M
            stats[name][1] += pick[0]
        if detail and live[0] > LONG_M and nearest <= NEAR_M:
            note = picks["note"]
            print(f"   {run} goal {record['goal_num']}: live L {live[0]:.2f} c {live[1]:.2f} g {live[2]:.2f}"
                  f" | note L {note[0]:.2f} c {note[1]:.2f} g {note[2]:.2f} goal-clr {note[4]:.2f}"
                  f" | nearest {nearest:.2f} | path {has_field}")
    if not n:
        continue
    total_n += n
    for name in total:
        total[name][0] += stats[name][0]; total[name][1] += stats[name][1]
    print(f"{run:<12}{n:>3} | " + " | ".join(f"{stats[k][0]:>3} {stats[k][1]/n:>6.2f}" for k in stats))
print(f"{'ALL':<12}{total_n:>3} | " + " | ".join(f"{total[k][0]:>3} {total[k][1]/total_n:>6.2f}" for k in total))
