---
version: "1.2"
generated: "2026-12-15"
covers:
  - dome_nav/decision_record.py
---

# decision_record.py — a replayable record of every goal pick

Telemetry says *what* the explorer did: goal 7 was sent, it timed out. It does
not say what the explorer was looking at when it chose goal 7. Without that,
a question like "would a different scorer have picked better?" can only be
answered by running the robot again.

`decision_record.py` closes that gap. For every goal sent it stores
**everything the pick was made from**, so the pick can be re-run offline,
through the live scorer or a different one (`13-decision_replay.md`).

## Where the records go

One JSON line per goal, in a file beside the session's telemetry file:

```python
def decisions_path(telemetry_path: str) -> str:
    return f"{telemetry_path.removesuffix('.jsonl')}.decisions.jsonl"
```

Keeping it a separate file is deliberate. A record holds a whole map, so it is
far larger than a telemetry row; mixing them would make the telemetry file
slow to `tail` and awkward to read.

## What a record holds

```python
def encode_decision(
    ctx: ExploreContext, goal_num: int, goal_xy: XY, algorithm: dict
) -> dict:
    grid_bytes = array("b", ctx.map_data).tobytes()
    return {
        "goal_num": goal_num,
        "goal_xy": list(goal_xy),
        "robot_xy": list(ctx.robot_xy),
        "start_xy": list(ctx.start_xy) if ctx.start_xy is not None else None,
        "blacklist": sorted(list(xy) for xy in ctx.blacklist),
        "params": asdict(ctx.params),
        "map_info": asdict(ctx.map_info),
        "map_zlib_b64": base64.b64encode(zlib.compress(grid_bytes)).decode("ascii"),
        "algorithm": algorithm,
    }
```

The fields are exactly an `ExploreContext`, plus two things:

- **`goal_num` and `goal_xy`** tie the record to its telemetry rows and give
  the replay something to compare against.
- **`algorithm`** is the algorithm's own `decision_record()` hook result,
  passed through unread. For the frontier algorithm that is its tuning and the
  ranked candidates; for an algorithm without the hook it is `{}`.

The node never looks inside `algorithm`. That keeps this module, like the
node, ignorant of what a "frontier" is.

## Packing the map

An occupancy grid is a flat list of small integers: `-1` unknown, `0` free,
`100` occupied. Three steps turn it into a JSON-safe string:

```mermaid
flowchart LR
    G[int8 grid<br/>-1 / 0 / 100] --> A["array('b').tobytes()<br/>1 byte per cell"]
    A --> Z[zlib.compress]
    Z --> B[base64<br/>ASCII text]
```

- **`array("b")`** stores each cell as one signed byte, which fits the value
  range exactly.
- **zlib** does well here because a grid is mostly long runs of the same
  value, the best case for its run-and-repeat matching.
- **base64** costs a third more bytes, but lets the record stay a single line
  of plain JSON.

`decode_context` runs the three steps backwards and rebuilds the
`ExploreContext`, restoring the tuples and the set that JSON flattened to
lists.

## The writer

```python
class DecisionWriter:
    def __init__(self, telemetry_path: str):
        self.path = decisions_path(telemetry_path)
        self.file = None

    def write(self, record: dict):
        if self.file is None:
            self.file = open(self.path, "w")
        self.file.write(json.dumps(record) + "\n")
        self.file.flush()
```

The file is opened **on the first write**, so a session that never sends a
goal leaves no empty file behind. Each record is flushed, so a run that is
killed keeps every decision made up to that point.

## Observations

1. **Each record stores the full map.** Consecutive maps differ little, so
   storing a delta against the previous record would shrink the file a great
   deal, at the cost of records that can no longer be read alone.
2. **No format version.** A field rename would break old files silently;
   a `version` key would let `decode_context` say so.
3. **`read_decisions` loads the whole file.** Fine for a session of tens of
   goals; a generator would suit long runs better.
4. **The file is opened with `"w"`.** Two sessions sharing a telemetry path
   would overwrite each other; `TelemetryWriter` picks a unique
   file name (a `-N` suffix on a clash), which prevents it.
