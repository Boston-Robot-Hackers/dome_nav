---
version: "1.1"
generated: "2026-12-15"
covers:
  - dome_nav/explore_events.py
---

# One Path for Important Events — `explore_events.py`

When you follow the robot around, you want to know *what it's doing* without
reading a wall of Nav2 output. So the nodes report **important
events**: a goal sent, a goal reached or failed, wedged, map saved, and so on.
Each of them must show up in three places, identically:

1. the **telemetry file**, for analysis afterwards;
2. **one log line**, for the terminal;
3. the **`/dome_nav/events` topic**, which `event_announcer` speaks.

If each node did those three things by hand, they would drift apart. This
module makes it **one call**.

```mermaid
flowchart LR
    E[explorer / slam_manager] -->|"emit(event, summary, **fields)"| EM[EventEmitter]
    EM -->|always| T[TelemetryWriter<br/>.jsonl row]
    EM -->|summary given| L[logger<br/>one line]
    EM -->|summary given| P[EventPublisher<br/>/dome_nav/events]
    P --> A[event_announcer] --> S[/announcement → speech/]
```

## `emit`: the summary decides what counts as important

```python
def emit(
    self, event: str, summary: str | None = None, level: str = "info", **fields
) -> dict:
    row = build_row(self.telemetry.source, event, fields)
    self.telemetry.write_row(row)
    if summary is not None:
        log_at(self.logger, level, summary)
        self.publish_fn(json.dumps(row))
    return row
```

The single switch is **`summary`**:

- **Given:** the event is important. Its plain-words line is logged and the
  row is published.
- **`None`:** the row goes to telemetry only. Repeated `no_frontier` ticks use
  this, so telemetry keeps the full record while the log and the speaker hear
  about it once.

The *published* payload is the *telemetry* row, byte for byte. Anyone
listening on the topic sees the same fields an analyst later sees in the
file. The topic defines no separate message schema to keep in step.

## A quirk of rclpy logging: one severity per call site

The obvious `getattr(logger, level)(summary)` fails at runtime:

> `ValueError: Logger severity cannot be changed between calls.`

rclpy caches some state for each *call site* (file and line), and it refuses
a call site whose severity changes. So `log_at` gives each level its own line:

```python
def log_at(logger, level: str, text: str):
    # One call site per severity: rclpy rejects a call site whose level varies.
    if level == "info":
        logger.info(text)
    elif level == "warning":
        logger.warning(text)
    elif level == "error":
        logger.error(text)
    else:
        raise ValueError(f"Unknown log level {level!r}")
```

A side effect: every event's log line names `explore_events.py` as its
source location, not the node. The logger *name* (`explore_manager_node`,
`slam_manager_node`) still says who logged it.

## `EventPublisher`: publishing that survives shutdown

```python
class EventPublisher:
    def __init__(self, node):
        self.publisher = node.create_publisher(String, EVENTS_TOPIC, 10)

    def __call__(self, payload: str):
        if not rclpy.ok():
            return
        self.publisher.publish(String(data=payload))
```

The final events of a run (`session_end` on SIGTERM, the last `map_saved`)
are emitted from `finally` blocks, *after* the ROS context is gone. Publishing then would raise. Skipping it is
safe, because no subscriber could hear it anyway, and the row has already
reached telemetry and the log.

It's a callable object rather than a bound method so both nodes share it.
Its `publisher` attribute is exposed so tests can mock just the publish.

## Where the rule is enforced

`test_info_logging_only_through_the_emitter` scans the package source and
fails if `.info(` appears anywhere except this module. So "INFO means
important event" is a **checked invariant**, not a convention that wears away
over time.

## Observations and possible improvements

- **The module name is narrower than its use.** slam_manager uses it too.
  `nav_events.py` would fit better; renaming means touching every import.
- **The level is a string.** An `Enum` (or passing the logger method) would
  catch typos statically instead of at the first emit. The `ValueError` only
  fires once the bad call runs.
- **The validation runs late.** A bad level raises *after* the telemetry row
  is written. That's harmless, since it's a programming error caught by
  tests, but checking first would be tidier.
- **There's no explicit schema for event names.** The phrase table in
  `event_announcer_node.py` and the emit calls agree only by string. A shared
  `EVENT_NAMES` constant, or a test that every emitted name has a phrase,
  would catch drift.
