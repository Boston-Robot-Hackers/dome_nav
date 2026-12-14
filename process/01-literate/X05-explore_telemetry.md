---
version: "2.1"
generated: "2026-12-13"
---

# Session Telemetry — `explore_telemetry.py`

`explore_telemetry.py` writes one **JSON-lines** file per session under
`~/.dome/telemetry/`. Each line is one event row. The explorer writes
`explore-…` files and slam_manager writes `slam-…` files.

Since F38 the module follows the **DOME telemetry convention**, which every
package's telemetry writer is meant to share (see `notes.md`, *Telemetry
convention*):

- **Name:** `<source>-<YYYY-MM-DD>[-<map>][-N].jsonl`
- **Rows:** start with `source`, `event`, `stamp`, `ts`, then the event's own
  fields.

The module is small and has no ROS imports. It builds rows and file names and
appends rows to the file. Deciding *which* rows are important (logged, spoken)
is `explore_events.py`'s job.

## Why JSON lines

JSONL is the right format for *append-only event logs*:

- A run killed mid-session still leaves a **valid file** up to the last
  flushed line. A truncated JSON array would be unparseable.
- `tail -f` and `jq` work line by line, with no framing.
- `.jsonl` (not `.json`, as before F38) tells tools what the content is.

## Building a row

`build_row` is a pure function: the four convention fields first, then the
caller's fields. Python dicts keep insertion order, so `json.dumps` writes
them in that order too, and a raw file reads naturally.

```python
def build_row(source, event, fields, now=None):
    stamp = (now or datetime.now()).isoformat(timespec="milliseconds")
    return {
        "source": source,
        "event": event,
        "stamp": stamp,
        "ts": round(time.monotonic(), 3),
        **fields,
    }
```

Each row carries **two clocks**, for different jobs:

- **`stamp`** is local wall time, so you can match a row to what you saw while
  following the robot, or to another package's log. Before F38 rows had no
  wall time at all.
- **`ts`** is monotonic, unaffected by NTP steps, so the gap between two rows
  is always a correct elapsed time.

Rows are built *outside* the writer so `EventEmitter` can publish the exact
same dict it wrote. This also lets tests mock the writer and still check real
rows.

## Collision-safe file names

```python
def build_telemetry_filename(source, map_name, now=None) -> str:
    date_str = (now or datetime.now()).strftime("%Y-%m-%d")
    safe_map = re.sub(r"[^a-zA-Z0-9_]", "_", map_name)[:32]
    stem = f"{source}-{date_str}" + (f"-{safe_map}" if safe_map else "")
    candidate = f"{stem}.jsonl"
    suffix = 2
    while os.path.exists(os.path.join(telemetry_dir(), candidate)):
        candidate = f"{stem}-{suffix}.jsonl"
        suffix += 1
    return candidate
```

Notable choices:

- **ISO date.** Files sort by date and never alias across years. The old
  `dd-mon` stamp did both.
- **`-` is not allowed in the map part.** It becomes `_`, so `-` only ever
  separates source, date, map and suffix, and a name splits unambiguously.
- **An empty map name drops the map part**, rather than writing `-session` or
  similar.
- **Linear probing for `-N`.** It's fine at a handful of runs per day.

## The writer

```python
class TelemetryWriter:
    def __init__(self, source, map_name=""):
        ...
        self.file = None            # opened on the first row (F45)

    def write_row(self, row):
        if self.file is None:
            self.file = open(self.path, "w")
        self.file.write(json.dumps(row) + "\n")
        self.file.flush()

    def close(self):
        if self.file is not None:
            self.file.close()
```

**The file is opened on the first row, not in the constructor.** A launch that is
stopped before any event leaves no empty file behind. `close()` copes with a file
that was never opened. The *name*, though, is still chosen in the constructor, by
`build_telemetry_filename`, so the `-N` probing sees only files that exist.

The `flush()` after each row trades a little throughput for losing at most
the in-flight line on a kill. At a few events per goal, that cost doesn't
matter. `path` is public so the explorer can name the file in its
`session_start` log line.

## Observations and possible improvements

- **`flush()` without `fsync`.** The data survives a process kill but not a
  power loss, because it may still sit in the page cache. A periodic
  `os.fsync` would harden it if the Pi loses power abruptly.
- **No context manager.** The file is opened on the first row and closed
  from each node's `finally`. A context manager, or `weakref.finalize`, would
  make a leaked handle harder to cause.
- **The other two writers aren't on the convention yet.** `dome_control`'s
  CSV writer and `dome_telemetry`'s battery log have chores in their own
  repos. Until then, `~/.dome/telemetry/` holds three formats.
- **The file belongs to the node, not the session.** It opens at the first
  event, but a long-lived explorer serving several sessions still writes them all
  to one file.
