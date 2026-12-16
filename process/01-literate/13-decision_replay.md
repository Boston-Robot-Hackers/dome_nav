---
version: "1.2"
generated: "2026-12-15"
covers:
  - dome_nav/decision_replay.py
---

# decision_replay.py — trying a different scorer without the robot

Changing how the explorer scores frontiers is easy. Finding out whether the
change is *better* is not: a run takes minutes, needs the robot, and no two
runs see the same map.

`decision_replay.py` takes the other route. It reads the decision
records of a real run (`X13-decision_record.md`) and asks, for each goal:
*given exactly what the explorer knew then, what would another scorer have
picked?* This is a **counterfactual replay**, the same idea as backtesting a
trading rule on past prices.

## The shape of a replay

```mermaid
flowchart TD
    R[decision record] --> C[decode_context<br/>ExploreContext]
    R --> T[recorded tuning<br/>FrontierParams]
    C --> S{scorer}
    T --> S
    S --> L[live]
    S --> N[no_clearance]
    S --> NB[no_clearance_bonus]
    S --> M[metre_cost]
    S --> P[path_distance]
    L --> X[replayed goal]
    N --> X
    NB --> X
    M --> X
    P --> X
    X --> D[compare with recorded goal<br/>changed? nearer or farther?]
```

A scorer is any function from a context and tuning to a goal:

```python
GoalScorer = Callable[[ExploreContext, FrontierParams], XY | None]

SCORERS: dict[str, GoalScorer] = {
    "live": live_goal,
    "no_clearance": no_clearance_goal,
    "no_clearance_bonus": no_clearance_bonus_goal,
    "metre_cost": metre_cost_goal,
    "path_distance": path_distance_goal,
}
```

## The five scorers

### `live`: the control

```python
def live_goal(ctx: ExploreContext, frontier: FrontierParams) -> XY | None:
    return FrontierAlgorithm(frontier).next_goal(ctx).xy
```

This runs the real algorithm with the recorded tuning, so it **must reproduce
the recorded goal**. It is the control in the experiment: if `live` reports
changed picks, the record or the replay is wrong, and no other column
can be trusted.

### `no_clearance`: one weight off

```python
def no_clearance_goal(ctx: ExploreContext, frontier: FrontierParams) -> XY | None:
    return live_goal(ctx, replace(frontier, w_clearance=0.0))
```

An *ablation*: switch one term off and see what moves. Setting the weight to
zero also drops the clearance floor filter, which is only active with a
clearance weight, so this measures the whole clearance mechanism, not the
scorer alone.

### `no_clearance_bonus`: keep the floor, drop the bonus

`no_clearance` switches off two things at once (the bonus scorer and the floor
filter). This one removes **only the bonus**: it builds the live registry, filters
out `score_clearance_bonus` from its scorers, and scores the cells again, so the
floor still keeps the robot off cells too near a wall. Comparing it with
`no_clearance` separates what the floor does from what the bonus does. It builds
its cells with `clearance_field` and no path field, so its distances are
straight-line.

### `path_distance`: the same algorithm, path lengths

```python
def path_distance_goal(ctx: ExploreContext, frontier: FrontierParams) -> XY | None:
    return live_goal(ctx, replace(frontier, use_path_distance=True))
```

It asks what the live algorithm would have picked had `use_path_distance` been on. Its summary also carries a `no_path` count: `has_no_path` rebuilds the
path field and counts the recorded picks whose frontier cell no drivable path
reaches. The report gets a `no_path` column, `-` for the other scorers.

### `metre_cost`: a cost in real units

The live scorer normalises each term to 0–1 across the candidates, then takes
a weighted sum. That makes the weights hard to reason about: a weight's effect
depends on the spread of that tick's candidates. This alternative puts every term in **metres**:

```python
def metre_cost(cell: CellCtx, cluster_length_m: float) -> float:
    clearance_m = cell.clearance_cells * cell.map_info.resolution
    return (
        cell.dist_to_robot_m
        + W_C * max(0.0, C_REF_M - clearance_m)
        - W_G * min(cluster_length_m, G_CAP_M)
    )
```

- **Distance** is the base cost, one metre per metre.
- **Clearance** adds a penalty only below `C_REF_M` (0.4 m); past that, more
  room is worth nothing. At most it costs 0.4 m of travel.
- **Opening size** earns a discount, capped at `G_CAP_M` (2 m), so a big
  opening is worth at most 1 m of extra travel.

Each constant reads as a trade: *how many metres further would I drive for
this?* The distance is straight-line, because this scorer builds its cells without a
path field. It returns the cell's own goal (`goal_world_xy`), so the inset is the
same as the live one. This scorer uses the live filters and is **never wired into the
explorer**; it exists only to be measured here.

## Judging a replayed pick

```python
is_changed = math.dist(replayed_xy, recorded_xy) > SAME_GOAL_M
dist_change_m = math.dist(replayed_xy, ctx.robot_xy) - math.dist(
    recorded_xy, ctx.robot_xy
)
```

Two numbers per goal:

- **changed:** the pick landed more than 5 cm from the recorded goal. The
  tolerance absorbs float rounding in the stored positions.
- **`dist_change_m`:** negative when the replayed goal is nearer the robot.

`replay_all` runs every record through every scorer and reports, per scorer,
how many picks changed and the mean distance change. Records without frontier
tuning (another algorithm's) are skipped.

## What a replay cannot tell you

A replay judges **one pick at a time, on the map the live run produced**. Had
the other scorer been driving, the robot would have gone elsewhere and seen a
different map, and every later decision would differ.

So the output answers "how often, and in which direction, do the scorers
disagree?", not "which run would have finished sooner?". It is a cheap filter
for ideas before a real run, not a replacement for one.

## Observations

1. **`metre_cost_cells` finds clusters and builds contexts itself,** repeating
   part of what `score_frontiers` does. If the metre cost graduates, it should
   become a scorer in the registry.
2. **The metre-cost constants are module globals.** Sweeping them means editing the
   file; passing them in would allow a parameter sweep over one recording.
3. **Only the mean distance change is reported.** A few large moves and many
   small ones look the same; a median or a per-goal table would say more.
4. **Goal quality is not scored.** A changed pick is not a better pick; pairing
   the replay with the recorded outcome (did that goal time out?) would show
   whether the changes land on the goals that failed.
