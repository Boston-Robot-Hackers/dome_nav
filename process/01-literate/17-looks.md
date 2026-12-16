---
version: "1.0"
generated: "2026-12-15"
covers:
  - dome_nav/look_points.py
  - dome_nav/look_pass.py
---

# Looking Without Going: `look_points.py` and `look_pass.py`

## The problem

The explorer refuses some frontier edges for good. The gap may be too narrow for the robot, or no path may reach it, or the edge may be too small. Such an edge is *settled*: no later tick could turn it into a goal.

Refusing to **drive** there is right. But the robot may have seen the opening only from afar, and the space behind it stays off the map. A *look* is the answer: stop at a safe place with a clear view of the edge, and let the lidar see in.

The two modules split the question:

- **`look_points.py`**: *where* could the robot stand to see this edge? It is geometry on one tick's map.
- **`look_pass.py`**: *which* edge next, and when to stop? It remembers what the session has already looked at.

Looks are off by default (`look_pass` is `False`). A comment on that setting in `frontier_params.py` gives the reason: on the robot, 11 looks cost 300 s for about 2 m² of map.

## Finding a place to stand

A cell qualifies as a look point if all of these hold:

1. It is known free.
2. It is at least the clearance floor from any wall.
3. The robot has a path to it.
4. It is within 3 m of the edge.
5. It has a clear line of sight to at least half of the edge's cells.

The **nearest qualifying cell to the edge** wins. A look point has no heading, because the lidar sees all round.

### Cheap tests first

The line-of-sight test is by far the costliest: one Bresenham line per edge cell, for every candidate. So `candidate_cells` applies the four cheap tests and sorts by distance, and `find_look_point` then tests sight from the nearest outward, stopping at the first success:

```python
for dist_m, index in candidate_cells(grid, edge, rules):
    seen = count_seen(grid, index, edge)
    if seen >= rules.min_seen_fraction * len(edge):
        return LookPoint(index, cell_to_world(index, grid.map_info), dist_m, seen)
return None
```

Because the candidates are sorted, the first one that passes is also the best one. This is *lazy evaluation in best-first order*.

### What blocks sight

`has_line_of_sight` requires **every** cell on the line to be known free. Unknown cells block it just as walls do. That is cautious: the line may well be open, but a look that turns out to see nothing costs a drive.

## Choosing the next look

`LookPass.next_look` is called in two situations, told apart by `max_path_m`:

- **The last pass** (`None`). No normal goal is left and every edge is settled. Any distance will do.
- **On the way** (a distance). Normal goals remain, but a look point is close by path, so looking now saves coming back.

```mermaid
flowchart TD
    A[next_look] --> B{looks on, and<br/>under the caps?}
    B -->|no| N[None]
    B -->|yes| C[keep edges that are big enough,<br/>not looked at, near enough, settled]
    C --> D[best_look: shortest path<br/>to a look point]
    D -->|none| N
    D --> E[mark every edge<br/>seen from there as looked at]
    E --> F[return the look]
```

Among the candidates, the look point with the **shortest path** wins, not the one nearest its edge. The first rule decides where to stand for one edge; this one decides which edge comes next.

### Is the edge really settled?

`is_settled_edge` answers by running the **same filters as the normal pick** (`build_registry`, chapter 6) over the edge's cells, and checking that each cell's first refusal is in `SETTLED_REFUSALS`. Reusing the filters means a new one can't make the two disagree.

Two cases are decided without the filters. An edge outside `max_explore_radius` is never settled, so it gets no look. An edge under `min_frontier_size` always is.

### Remembering edges that keep changing

Clusters are rebuilt from every new map, so an edge has no lasting identity. `LookPass` remembers each edge by its **centroid**, and treats a centroid within 0.5 m (`SAME_EDGE_M`) as the same edge.

Choosing a look marks *every* edge it sees enough of, so one stop can cover several:

```python
for edge in edges:
    if sees_edge(grid, look.cell_index, edge, rules):
        self.looked.append(centroid(edge, ctx))
```

The marking happens when the look is **chosen**, not when the robot arrives. If the drive fails, the edge isn't tried again. That gives up some coverage, but no edge can be looked at over and over.

### Two caps

- **`look_max_count`**: at most this many looks per session.
- **`look_max_s`**: no new look once this long has passed since the first one.

The clock is passed to the constructor, so tests can check the time cap without waiting.

## Sharing the tick's work

A look needs the clearance field and the path field, and both are costly. The normal pick has often computed them already. `look_grid` reuses them from `ScoredCells` and builds only what is missing. If there is still no path field, because the robot has nowhere to drive from, there is no look.

## Observations

- **A failed look is never retried.** The choice is deliberate, but one aborted drive can lose an edge for the whole session. Marking an edge on arrival, with a limit of two tries, would still guarantee an end.
- **`SAME_EDGE_M` can merge two edges.** Two small gaps less than 0.5 m apart, as on either side of a door post, count as one once the first is looked at.
- **Candidate search is brute force.** It scans a square around the edge, and measures each cell's distance to every edge cell. A distance transform from the edge would give the same distances in one pass.
- **Nothing measures what a look gained.** Recording the newly known area after each look would show which of them are worth their time.
