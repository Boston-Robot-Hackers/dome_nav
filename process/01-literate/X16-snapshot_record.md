---
version: "1.0"
generated: "2026-12-15"
covers:
  - dome_nav/snapshot_record.py
---

# Appendix — `snapshot_record.py`

## What it is for

When the explorer gives up on a goal, the question afterwards is usually "what did the costmap look like just then?" The telemetry row gives the goal and the outcome, but not the map. A *snapshot* keeps it: the SLAM map, the global costmap, and the state the decision depended on.

It is the counterpart of the decision record (`X13-decision_record.md`). A decision record explains why a goal was **picked**. A snapshot explains why one **failed**, or why there was none.

## When a snapshot is taken

The explorer node decides, from its `costmap_snapshots` parameter:

| Mode | Snapshots |
|---|---|
| `failures` (default) | Each rejected or failed goal, and the first and last tick of a streak with no target |
| `all` | The same, plus every goal sent |
| `off` | None |

`validate_snapshot_mode` raises `ValueError` for anything else, so a typo stops the node at startup instead of silently recording nothing.

## What it holds

One JSON line per snapshot:

- **`trigger`** and `stamp`: what caused it, and when.
- **`goal_num`, `goal_xy`, `robot_xy`**: the positions are `null` when there is no goal or no known pose.
- **`blacklist`**: the goals to avoid at that moment.
- **`rejected`**: the candidates the node turned down on that tick.
- **The map and the costmap**, each as its size and position plus its cells.

The cells are packed as in the decision record: one signed byte per cell, compressed with zlib, then base64 so the result fits in JSON.

```python
grid_bytes = array("b", grid.data).tobytes()
```

`decode_grid` reverses it. A grid the node hasn't received yet is stored as `null` and decodes to `None`, so "no costmap yet" can't be mistaken for an empty one.

## Why a file of its own

Snapshots go in `<telemetry file>.snapshots.jsonl`, beside the session's other files. They can't share the decisions file, because the replay tool (chapter 13) treats every row there as a pick.

`SnapshotWriter` inherits from `DecisionWriter` and changes only the path:

```python
class SnapshotWriter(DecisionWriter):
    def __init__(self, telemetry_path: str):
        super().__init__(telemetry_path)
        self.path = snapshots_path(telemetry_path)
```

So it behaves the same way: the file is opened on the first write, and every line is flushed. A session without failures leaves no file.

```mermaid
flowchart LR
    N[explorer node] -->|goal picked| D[.decisions.jsonl]
    N -->|goal failed,<br/>or no target| S[.snapshots.jsonl]
    N -->|every event| T[.jsonl telemetry]
```

## Observations

- **No tool reads the file.** `decode_grid` exists, but its only callers are tests and whatever script a person writes. A small viewer that draws one snapshot, with the goal, the robot and the blacklist on the costmap, would make the file much easier to use.
- **The packing code is repeated** in `decision_record.py`. One shared pair of pack and unpack functions would keep the two formats in step.
- **The inheritance is for convenience.** A snapshot writer isn't a kind of decision writer. A plain line writer that takes a path would serve both.
