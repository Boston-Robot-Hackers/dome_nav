#!/usr/bin/env python3
# event_announcer_node.py — speak dome_nav's important events on /announcement
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-11-24
# Updated: 2026-12-15
# Open Source Under MIT license
"""Turn ``/dome_nav/events`` rows into short spoken phrases (F38).

Subscribes to the JSON rows ``EventEmitter`` publishes and sends one
``dome_voice_msgs/Announcement`` per phrase on ``/announcement``, where
dome_voice's ``speech_output`` speaks them in order. Events with no phrase are
ignored. ``phrase_for`` is pure so the wording is testable without ROS.

No rate limiting here: ``speech_output`` already speaks one message at a time
in arrival order, and dome_nav emits only a couple of events per goal.
"""

import json

import rclpy
from dome_voice_msgs.msg import Announcement
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from dome_nav.explore_events import EVENTS_TOPIC

SESSION_END_PHRASES = {
    "EXPLORED_DONE": "Exploration done, {reached} of {goals_sent} goals.",
    "NO_TARGETS_BLOCKED": "Exploration blocked, {reached} of {goals_sent} goals.",
    "STOPPED": "Exploration stopped.",
}

FIXED_PHRASES = {
    "wedged": "I'm wedged. Stopping.",
    "no_frontier": "No frontiers, waiting.",
    "blacklist_cleared": "Retrying blocked frontiers.",
    "map_fresh": "Starting a new map.",
    "map_saved": "Map saved.",
    "map_save_failed": "Map save failed.",
    "map_load_failed": "Map load failed. Starting fresh.",
}


def goal_sent_phrase(row: dict) -> str:
    dist_m = row["dist_m"]
    if dist_m < 0:  # robot pose unknown when the goal was sent
        return f"Goal {row['goal_num']}."
    return f"Goal {row['goal_num']}, {dist_m:.1f} meters."


def goal_result_phrase(row: dict) -> str:
    goal_num, status = row["goal_num"], row["status"]
    if status == "reached":
        return f"Goal {goal_num} reached."
    if status == "stuck":
        return f"Goal {goal_num}, I'm stuck."
    return f"Goal {goal_num} failed, {status}."


def session_end_phrase(row: dict) -> str:
    phrase = SESSION_END_PHRASES[row["outcome"]].format(**row)
    count = row.get("frontiers_left")
    if not count or row["outcome"] == "STOPPED":
        return phrase
    return f"{phrase} {count} {'frontier' if count == 1 else 'frontiers'} not reached."


def phrase_for(row: dict) -> str | None:
    """Spoken phrase for one event row; None for events that aren't spoken."""
    event = row["event"]
    if event in FIXED_PHRASES:
        return FIXED_PHRASES[event]
    if event == "session_start":
        return f"Exploring, map {row['map_name']}."
    if event == "goal_sent":
        return goal_sent_phrase(row)
    if event == "goal_result":
        return goal_result_phrase(row)
    if event == "session_end":
        return session_end_phrase(row)
    if event == "map_loaded":
        return f"Loaded map {row['map_name']}."
    return None


class EventAnnouncerNode(Node):
    def __init__(self):
        super().__init__("event_announcer")
        self.announcement_pub = self.create_publisher(Announcement, "/announcement", 10)
        self.create_subscription(String, EVENTS_TOPIC, self.on_event, 10)

    def on_event(self, msg: String):
        phrase = phrase_for(json.loads(msg.data))
        if phrase is None:
            return
        announcement = Announcement()
        announcement.text = phrase
        announcement.priority = Announcement.PRIORITY_STATUS
        announcement.stamp = self.get_clock().now().to_msg()
        announcement.source = "dome_nav"
        self.announcement_pub.publish(announcement)


def main():
    rclpy.init()
    node = EventAnnouncerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C or the launcher's SIGTERM: a normal stop
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
