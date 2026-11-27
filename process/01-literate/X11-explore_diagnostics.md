---
version: "1.0"
generated: "2026-11-26"
---

# Appendix — `explore_diagnostics.py`

Pure text formatters that explain **why a session ran out of goals**. They read
only plain data, so they run and are tested without ROS. Costmap-reading dumps
live in `costmap_diagnostics.py`.

```mermaid
flowchart LR
    C["clusters"] --> X["format_frontier_exhaustion"]
    C --> S["format_cluster_summary"]
    X --> L["one line per cluster:<br/>size, distance, skip reasons"]
```

## Naming the filter that rejected a cluster

Each cluster line ends in `OK` or `SKIP:` plus every reason that applies.

```python
return "SKIP:" + ",".join(reasons) if reasons else "OK"
```

This turns "no usable frontier" into something you can act on: too small, too
near, too far or blacklisted.

## The bounded summary

`format_cluster_summary` is appended to a navigation-failure dump. It lists at
most ten clusters and counts the rest, so one failure cannot flood the log.

## Observations and possible improvements

- **Reasons are computed apart from selection.** The formatter re-derives the
  filters, so a new filter in `frontier_explorer` can go unreported.
- **Clearance rejection is not reported.** The reasons cover size, blacklist
  and distance only, so a cluster dropped by the clearance floor can read `OK`.
- **Centroids** of curved clusters can lie off the frontier.
