#!/usr/bin/env python3
# slam_manager_node.py — lifecycle node: watches /map, persists slam_toolbox pose graph
# Author: Pito Salas and Claude Code
# Version: 6
# Created: 2026-11-24
# Updated: 2026-12-17
# Open Source Under MIT license

import functools
import os
import signal
import threading
from datetime import datetime
from enum import Enum, auto

import rclpy
from dome_common.files import dome_home
from nav_msgs.msg import OccupancyGrid
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.signals import SignalHandlerOptions
from slam_toolbox.srv import DeserializePoseGraph, SerializePoseGraph
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dome_nav.explore_events import EventEmitter, EventPublisher
from dome_nav.explore_telemetry import TelemetryWriter
from dome_nav.map_files import MapGrid, write_map_files

SAVE_MAP_SERVICE = "/dome_nav/save_map"
# How often main() looks for a stop signal between callbacks.
STOP_POLL_S = 0.5
# The launcher force-kills a node about 3 s after its SIGINT (I30), so the
# save at shutdown must give up well inside that.
SHUTDOWN_SAVE_TIMEOUT_S = 2.0


def default_map_path() -> str:
    return os.path.join(dome_home(), "slam_map")


class Load(Enum):
    """What became of the saved map this run was asked to continue."""

    PENDING = auto()
    NOTHING_SAVED = auto()
    LOADED = auto()
    FAILED = auto()


class SlamManagerNode(LifecycleNode):
    def __init__(self):
        super().__init__("slam_manager_node")
        self.declare_parameter("map_persist_path", default_map_path())
        self.map_persist_path = (
            self.get_parameter("map_persist_path").get_parameter_value().string_value
        )
        self.declare_parameter("export_legacy_map", True)
        self.export_legacy_map: bool = (
            self.get_parameter("export_legacy_map").get_parameter_value().bool_value
        )
        self.map_name = os.path.basename(self.map_persist_path)
        started = datetime.now().astimezone()
        self.side_path = f"{self.map_persist_path}-{started:%Y%m%d-%H%M%S}"
        self.load = Load.PENDING
        # Plain (non-lifecycle) publisher: map events must go out in any
        # lifecycle state, including the final save in on_shutdown.
        self.telemetry = TelemetryWriter(source="slam", map_name=self.map_name)
        self.events = EventEmitter(
            self.telemetry, self.get_logger(), EventPublisher(self)
        )
        self.latest_map: OccupancyGrid | None = None
        self.map_sub = None
        self.status_pub = None
        self.serialize_client = None
        self.deserialize_client = None
        self.save_service = None

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.map_sub = self.create_subscription(OccupancyGrid, "/map", self.on_map, 10)
        self.status_pub = self.create_lifecycle_publisher(
            String, "/dome_nav/slam_status", 10
        )
        self.serialize_client = self.create_client(
            SerializePoseGraph, "/slam_toolbox/serialize_map"
        )
        self.deserialize_client = self.create_client(
            DeserializePoseGraph, "/slam_toolbox/deserialize_map"
        )
        self.save_service = self.create_service(
            Trigger, SAVE_MAP_SERVICE, self.on_save_request
        )
        self.get_logger().debug(f"Configured. path={self.map_persist_path}")
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        # Reuse an existing map of the same name: if a posegraph was saved from a
        # prior run, load it so this run continues that map instead of starting
        # fresh. Missing file -> skip silently, slam_toolbox maps from scratch.
        self.load_map_if_exists()
        return TransitionCallbackReturn.SUCCESS

    def load_map_if_exists(self):
        posegraph = f"{self.map_persist_path}.posegraph"
        if not os.path.exists(posegraph):
            self.load = Load.NOTHING_SAVED
            self.events.emit(
                "map_fresh",
                f"No saved map at {posegraph} — starting map {self.map_name} fresh.",
                map_name=self.map_name,
            )
            return
        if not self.deserialize_client.wait_for_service(timeout_sec=5.0):
            self.emit_load_failed("deserialize_map service unavailable")
            return
        req = DeserializePoseGraph.Request()
        req.filename = self.map_persist_path
        # resume at the graph's first node (the dock origin), matching
        # map_start_at_dock in the mapper config.
        req.match_type = DeserializePoseGraph.Request.START_AT_FIRST_NODE
        future = self.deserialize_client.call_async(req)
        future.add_done_callback(self.on_load_done)

    def on_load_done(self, future):
        if future.result() is None:
            self.emit_load_failed("deserialize_map returned no result")
            return
        self.load = Load.LOADED
        self.events.emit(
            "map_loaded",
            f"Loaded saved map from {self.map_persist_path}",
            map_name=self.map_name,
        )

    @property
    def save_path(self) -> str:
        """Where this run saves: the map's own name, or a name of this run's own.

        The map's own files may be replaced only when there are none, or when this
        run continues them. Otherwise a nearly empty map would replace a good one
        (I47).
        """
        if self.load in (Load.NOTHING_SAVED, Load.LOADED):
            return self.map_persist_path
        return self.side_path

    def emit_load_failed(self, reason: str):
        self.load = Load.FAILED
        self.events.emit(
            "map_load_failed",
            f"Map {self.map_name} not loaded ({reason}) — starting fresh. The saved "
            f"map is kept; this run saves as {os.path.basename(self.save_path)}.",
            level="error",
            map_name=self.map_name,
            reason=reason,
        )

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.destroy_entities()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
        # Synchronous final save: spin the service call to completion here, before the
        # node is destroyed. The old plain-Node main() fired this async after spin()
        # had already returned, so the callback never ran and the map was lost (I01).
        if self.latest_map is not None:
            self.save_map_sync()
        self.destroy_entities()
        return TransitionCallbackReturn.SUCCESS

    def destroy_entities(self):
        if self.map_sub is not None:
            self.destroy_subscription(self.map_sub)
            self.map_sub = None
        if self.status_pub is not None:
            self.destroy_lifecycle_publisher(self.status_pub)
            self.status_pub = None
        if self.serialize_client is not None:
            self.destroy_client(self.serialize_client)
            self.serialize_client = None
        if self.deserialize_client is not None:
            self.destroy_client(self.deserialize_client)
            self.deserialize_client = None
        if self.save_service is not None:
            self.destroy_service(self.save_service)
            self.save_service = None

    def ensure_map_dir(self):
        parent = os.path.dirname(self.map_persist_path)
        if parent:
            os.makedirs(parent, exist_ok=True)

    def on_map(self, msg: OccupancyGrid):
        first_map = self.latest_map is None
        self.latest_map = msg
        if first_map:
            self.get_logger().debug("Map received — slam_toolbox is mapping.")
        status = String()
        status.data = "mapping"
        self.status_pub.publish(status)
        if first_map and self.load is not Load.PENDING:
            self.save_map_async()

    def on_save_request(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Save now, for a caller such as the explorer at session end.

        The reply says only whether the save was started. How it ended is
        reported by the map_saved or map_save_failed event.
        """
        if self.latest_map is None:
            response.success = False
            response.message = "no map yet"
            return response
        response.success = self.save_map_async()
        response.message = (
            "save started" if response.success else "serialize_map unavailable"
        )
        return response

    def save_map_async(self) -> bool:
        """Start a pose-graph save; False when it could not be started."""
        if not self.prepare_save():
            return False
        request = self.serialize_request()
        future = self.serialize_client.call_async(request)
        future.add_done_callback(functools.partial(self.on_save_done, request.filename))
        return True

    def save_map_sync(self):
        # No waiting for the service here: when a launch stops the stack,
        # slam_toolbox is usually gone already, and waiting gets this node
        # force-killed with nothing logged (I30).
        self.ensure_map_dir()
        if not self.serialize_client.service_is_ready():
            self.emit_save_failed("slam_toolbox already stopped; no save at shutdown")
            return
        request = self.serialize_request()
        future = self.serialize_client.call_async(request)
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=SHUTDOWN_SAVE_TIMEOUT_S
        )
        self.on_save_done(request.filename, future)

    def prepare_save(self) -> bool:
        self.ensure_map_dir()
        if not self.serialize_client.wait_for_service(timeout_sec=5.0):
            self.emit_save_failed("serialize_map service unavailable")
            return False
        return True

    def emit_save_failed(self, reason: str):
        self.events.emit(
            "map_save_failed",
            f"Map {self.map_name} not saved ({reason}).",
            level="error",
            map_name=self.map_name,
            reason=reason,
        )

    def serialize_request(self) -> SerializePoseGraph.Request:
        req = SerializePoseGraph.Request()
        req.filename = self.save_path
        return req

    def on_save_done(self, path_stem: str, future):
        response = future.result()
        if response is None:
            self.emit_save_failed("serialize_map returned no result")
            return
        if response.result != SerializePoseGraph.Response.RESULT_SUCCESS:
            self.emit_save_failed(f"slam_toolbox could not write it: {response.result}")
            return
        self.events.emit(
            "map_saved",
            f"Pose graph saved to {path_stem}",
            map_name=os.path.basename(path_stem),
        )
        if self.export_legacy_map:
            self.write_latest_map(path_stem)

    def write_latest_map(self, path_stem: str):
        """Write the newest /map as `.pgm` and `.yaml` beside the pose graph."""
        info = self.latest_map.info
        write_map_files(
            path_stem,
            MapGrid(
                cells=self.latest_map.data,
                width=info.width,
                height=info.height,
                resolution_m=info.resolution,
                origin_xy=(info.origin.position.x, info.origin.position.y),
            ),
        )


def main():
    """Run until SIGINT or SIGTERM, then save the map and shut down.

    rclpy's own signal handlers shut the context down first, which finalizes
    the lifecycle node before on_shutdown runs, so the final save was never
    made. The signals are handled here and the context stays alive until the
    save has finished.
    """
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop_requested.set())
    node = SlamManagerNode()
    node.trigger_configure()
    node.trigger_activate()
    try:
        while not stop_requested.is_set():
            rclpy.spin_once(node, timeout_sec=STOP_POLL_S)
        node.trigger_shutdown()
    finally:
        node.telemetry.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
