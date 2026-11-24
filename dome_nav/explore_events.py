#!/usr/bin/env python3
# explore_events.py — one call per important event: telemetry, log, topic
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-24
# Updated: 2026-11-24
# Open Source Under MIT license
"""Single path for dome_nav's important events (F38).

``emit`` always writes the telemetry row. When the caller gives a ``summary``
the event counts as *important*: the summary is logged once at the given level,
and the row is published as JSON on ``/dome_nav/events`` (the topic
``event_announcer`` speaks from). Routine rows (repeated no-frontier ticks)
pass ``summary=None`` and reach telemetry only.
"""

import json

import rclpy
from std_msgs.msg import String

from dome_nav.explore_telemetry import build_row

EVENTS_TOPIC = "/dome_nav/events"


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


class EventPublisher:
    """publish_fn for EventEmitter: JSON rows as String on EVENTS_TOPIC."""

    def __init__(self, node):
        self.publisher = node.create_publisher(String, EVENTS_TOPIC, 10)

    def __call__(self, payload: str):
        # After SIGTERM the context is gone (I15, I18): the row still reaches
        # telemetry and the log, but publishing would raise.
        if not rclpy.ok():
            return
        self.publisher.publish(String(data=payload))


class EventEmitter:
    def __init__(self, telemetry, logger, publish_fn):
        """telemetry: TelemetryWriter; logger: rclpy logger; publish_fn(str)."""
        self.telemetry = telemetry
        self.logger = logger
        self.publish_fn = publish_fn

    def emit(
        self, event: str, summary: str | None = None, level: str = "info", **fields
    ) -> dict:
        row = build_row(self.telemetry.source, event, fields)
        self.telemetry.write_row(row)
        if summary is not None:
            log_at(self.logger, level, summary)
            self.publish_fn(json.dumps(row))
        return row
