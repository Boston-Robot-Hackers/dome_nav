---
version: "1.2"
generated: "2026-12-15"
covers:
  - dome_nav/costmap_diagnostics.py
---

# Appendix — `costmap_diagnostics.py`

Reads Nav2 costmaps and renders the **navigation-failure dump**. It depends on
`OccupancyGrid`, which is why it is split from the pure formatters.

## The cost scale

Nav2 publishes its 0–255 costmap rescaled onto an occupancy grid:

| Meaning | Raw | Published |
|---|---|---|
| Lethal | 254 | 100 |
| Inscribed | 253 | 99 |
| Unknown | 255 | -1 |

`LETHAL_THRESHOLD` is the inscribed value: a goal there puts the footprint in
certain collision, so the node does not send it.

## World to cell

```python
col = int((xy[0] - info.origin.position.x) / info.resolution)
row = int((xy[1] - info.origin.position.y) / info.resolution)
```

`costmap_cell_cost` returns `None` off the grid. `costmap_radius_costs` prints a
square neighbourhood as text.

## The dump

```mermaid
flowchart TD
    F["format_failure_diagnostics"] --> E["Nav2 error code name"]
    F --> P["goal and robot pose"]
    F --> G["global + local costmap neighbourhoods"]
    F --> B["blacklist"]
    F --> A["algorithm's own report, appended unread"]
```

The dump ends with the `ros2 action send_goal` command that starts a new run
(`EXPLORE_RESTART_COMMAND`).

## Observations and possible improvements

- **`int()` truncates toward zero**, so a point just below the origin maps to
  cell 0 and not off the grid.
- **Duplicated conversion** in the two cost readers.
