#!/usr/bin/env python3
# explore_telemetry.py — JSONL telemetry writer for dome_nav sessions
# Author: Pito Salas and Claude Code
# Version: 3
# Created: 2026-11-24
# Updated: 2026-12-17
# Open Source Under MIT license
"""JSON-lines telemetry under ``<DOME_HOME>/telemetry/`` (DOME convention, F38).

File name: ``<source>-<YYYY-MM-DD>[-<map>][-N].jsonl``; ``-N`` only on
collision. Every row carries ``source``, ``event``, ``stamp`` (ISO local wall
time) and ``ts`` (monotonic seconds), then the event's own fields.
"""

import json
import os
import re
import time
from datetime import datetime

from dome_common.files import dome_home


def telemetry_dir() -> str:
    return os.path.join(dome_home(), "telemetry")


class TelemetryWriter:
    def __init__(self, source: str, map_name: str = ""):
        os.makedirs(telemetry_dir(), exist_ok=True)
        self.source = source
        filename = build_telemetry_filename(source, map_name)
        self.path = os.path.join(telemetry_dir(), filename)
        # Opened on the first row: a launch stopped before any event leaves
        # no empty file behind (F45).
        self.file = None

    def write_row(self, row: dict):
        """Append one row built by build_row (see explore_events.EventEmitter)."""
        if self.file is None:
            # Held open for the session; closed in close().
            self.file = open(self.path, "w")  # noqa: SIM115
        self.file.write(json.dumps(row) + "\n")
        self.file.flush()

    def close(self):
        if self.file is not None:
            self.file.close()


def build_row(source: str, event: str, fields: dict, now: datetime | None = None):
    # Local time with no offset: the format of every log written so far.
    local_now = now or datetime.now().astimezone().replace(tzinfo=None)
    stamp = local_now.isoformat(timespec="milliseconds")
    return {
        "source": source,
        "event": event,
        "stamp": stamp,
        "ts": round(time.monotonic(), 3),
        **fields,
    }


def build_telemetry_filename(
    source: str, map_name: str, now: datetime | None = None
) -> str:
    """Return a unique ``<source>-<date>[-<map>][-N].jsonl`` name in telemetry_dir."""
    date_str = (now or datetime.now().astimezone()).strftime("%Y-%m-%d")
    safe_map = re.sub(r"[^a-zA-Z0-9_]", "_", map_name)[:32]
    stem = f"{source}-{date_str}" + (f"-{safe_map}" if safe_map else "")
    candidate = f"{stem}.jsonl"
    suffix = 2
    while os.path.exists(os.path.join(telemetry_dir(), candidate)):
        candidate = f"{stem}-{suffix}.jsonl"
        suffix += 1
    return candidate
