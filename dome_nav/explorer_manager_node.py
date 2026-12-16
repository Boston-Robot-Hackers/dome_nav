#!/usr/bin/env python3
# explorer_manager_node.py — Nav2 exploration session manager, pluggable algorithm
# Author: Pito Salas and Claude Code
# Version: 13
# Created: 2026-11-23
# Updated: 2026-12-15
# Open Source Under MIT license

import functools
import json
import math
import threading
import time
from datetime import datetime

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from dome_nav_msgs.action import ExploreArea
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import RCLError
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from dome_nav.costmap_diagnostics import (
    LETHAL_THRESHOLD,
    costmap_cell_cost,
    format_failure_diagnostics,
)
from dome_nav.decision_record import DecisionWriter, encode_decision
from dome_nav.explore_context import (
    OPTIONAL_HOOKS,
    ExploreAlgorithm,
    ExploreContext,
    ExploreParams,
    GoalOutcome,
    MapInfo,
    RenderContext,
)
from dome_nav.explore_events import EventEmitter, EventPublisher
from dome_nav.explore_markers import build_explore_markers
from dome_nav.explore_telemetry import TelemetryWriter
from dome_nav.frontier_algorithm import FrontierAlgorithm
from dome_nav.hello_world_algorithm import HelloWorldAlgorithm
from dome_nav.ros_params import declare_dataclass_params
from dome_nav.snapshot_record import (
    DEFAULT_SNAPSHOT_MODE,
    SnapshotWriter,
    encode_snapshot,
    grid_from_msg,
    validate_snapshot_mode,
)

XY = tuple[float, float]

# Registry of selectable exploration algorithms. The node instantiates the class
# named by the `explore_algorithm` ROS param; tests can still inject any
# ExploreAlgorithm via the constructor.
DEFAULT_ALGORITHM = "frontier"
ALGORITHM_REGISTRY: dict[str, type[ExploreAlgorithm]] = {
    "frontier": FrontierAlgorithm,
    "hello": HelloWorldAlgorithm,
}

GOAL_STATUS_NAMES = {5: "canceled", 6: "aborted"}

OUTCOME_NAMES = {
    ExploreArea.Result.EXPLORED_DONE: "EXPLORED_DONE",
    ExploreArea.Result.STOPPED: "STOPPED",
    ExploreArea.Result.NO_TARGETS_BLOCKED: "NO_TARGETS_BLOCKED",
}


def dist(xy_a: XY, xy_b: XY) -> float:
    return math.sqrt((xy_a[0] - xy_b[0]) ** 2 + (xy_a[1] - xy_b[1]) ** 2)


def rounded(xy: XY | None) -> list[float] | None:
    """Telemetry wire format: 3-decimal coordinate list, None when pose unknown."""
    return [round(xy[0], 3), round(xy[1], 3)] if xy is not None else None


def map_info_of(grid: OccupancyGrid) -> MapInfo:
    return MapInfo(
        width=grid.info.width,
        height=grid.info.height,
        resolution=grid.info.resolution,
        origin_x=grid.info.origin.position.x,
        origin_y=grid.info.origin.position.y,
    )


class ExplorerManagerNode(Node):
    # Timer frequency for the exploration loop.
    EXPLORE_HZ = 1.0

    # How many consecutive ticks the algorithm reports no usable goal (blocked)
    # before the node gives up and declares the session done.
    NO_TARGET_PATIENCE = 14

    # Goal timeout is a ceiling that grows with goal distance: base plus the time
    # to cover it at the slow speed measured on the robot. check_stuck is the main
    # way a hopeless goal ends; this only breaks Nav2 BT recovery loops.
    GOAL_TIMEOUT_BASE_S = 30.0
    GOAL_TIMEOUT_SPEED_MPS = 0.1

    # No-progress goal-abandon timeout, set above Nav2's progress_checker (10s) so
    # its BT recovery runs before the explorer cancels. Progress = dist dropped by
    # STUCK_PROGRESS_EPS or robot moved STUCK_MOVE_EPS.
    STUCK_T_S = 20.0
    STUCK_MOVE_EPS = 0.05
    STUCK_PROGRESS_EPS = 0.10

    # Max goal candidates per tick when a candidate maps outside the global costmap,
    # so a run of edge goals can't wedge the tick.
    MAX_GOAL_ATTEMPTS = 8

    # Same-pose (within STUCK_MOVE_EPS) stuck failures before declaring the robot
    # wedged and stopping; reselecting goals can't fix a wedged pose.
    WEDGED_STUCK_LIMIT = 3
    # After a "Start occupied" abort the costmap frees the robot's cells only on
    # a new /map: SETTLE lets it take that map in, MAX covers a map never coming.
    FRESH_MAP_SETTLE_S = 3.0
    FRESH_MAP_WAIT_MAX_S = 15.0

    def __init__(self, algorithm: ExploreAlgorithm | None = None):
        super().__init__("explore_manager_node")
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.save_map_client = self.create_client(Trigger, "/dome_nav/save_map")
        self.status_pub = self.create_publisher(String, "/explore/status", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/explore/markers", 10)
        self.events_pub = EventPublisher(self)
        # Explore is exposed as a cancellable primitive (F35): dome_mission drives
        # it via the ExploreArea action, not /intent. Timer + action share a
        # reentrant group so the blocking execute callback and the 1Hz tick run
        # concurrently under a MultiThreadedExecutor (see main).
        self.explore_cb_group = ReentrantCallbackGroup()
        self.explore_action_server = ActionServer(
            self,
            ExploreArea,
            "explore_area",
            execute_callback=self.execute_explore,
            goal_callback=self.on_explore_goal,
            cancel_callback=self.on_explore_cancel,
            callback_group=self.explore_cb_group,
        )
        self.active_goal_handle = None
        self.explored_area_m2 = 0.0
        # Grid subscriptions run only while exploring, same rationale and pattern
        # as the TF listener below: an idle node deserializes no grid traffic.
        # Must match the latched publishers' QoS to receive the last grid on
        # subscribe. Created in start_grids/exploration_start, torn down in
        # stop_grids/stop — never dynamically created+destroyed per read, which
        # used to race the executor's own wait-set rebuild (I01).
        self.map_qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_sub = None
        self.global_costmap_sub = None
        self.local_costmap_sub = None
        # TF listener runs only while exploring: /tf at ~40Hz costs ~8% CPU to
        # deserialize for a 1Hz pose. Started in exploration_start, torn down in stop.
        self.tf_buffer: tf2_ros.Buffer | None = None
        self.tf_listener: tf2_ros.TransformListener | None = None
        self.create_timer(
            1.0 / self.EXPLORE_HZ,
            self.explore_tick,
            callback_group=self.explore_cb_group,
        )

        # Shared params only; algorithm-specific tuning is declared by the
        # algorithm (tuning_cls, declared below). The shared set is declared
        # and read back generically from the ExploreParams dataclass.
        self.declare_parameter("explore_algorithm", DEFAULT_ALGORITHM)
        self.declare_parameter("map_name", "unknown")
        self.map_name: str = self.get_parameter("map_name").value

        self.telemetry = TelemetryWriter(source="explore", map_name=self.map_name)
        self.events = EventEmitter(self.telemetry, self.get_logger(), self.events_pub)
        self.decisions = DecisionWriter(self.telemetry.path)
        self.snapshots = SnapshotWriter(self.telemetry.path)
        self.declare_parameter("costmap_snapshots", DEFAULT_SNAPSHOT_MODE)
        self.snapshot_mode = validate_snapshot_mode(
            self.get_parameter("costmap_snapshots").value
        )
        # Candidates the node dropped on the latest tick (F45).
        self.last_rejected: list[dict] = []
        # A tick slower than the 1Hz timer would otherwise overlap itself in
        # the reentrant group and end a session several times (I29).
        self.tick_lock = threading.Lock()
        # Serializes session start and end: a session ends once (I29), and a
        # new one waits for the old one's teardown to finish (I34).
        self.session_lock = threading.Lock()

        self.params = declare_dataclass_params(self, ExploreParams)
        if algorithm is not None:
            self.algorithm = algorithm
        else:
            chosen = self.get_parameter("explore_algorithm").value
            if chosen not in ALGORITHM_REGISTRY:
                self.get_logger().warning(
                    f"Unknown explore_algorithm '{chosen}'; "
                    f"falling back to '{DEFAULT_ALGORITHM}'."
                )
                chosen = DEFAULT_ALGORITHM
            self.algorithm = ALGORITHM_REGISTRY[chosen]()
        tuning_cls = getattr(self.algorithm, "tuning_cls", None)
        if tuning_cls is not None:  # node declares the algorithm's params for it
            self.algorithm.apply_params(declare_dataclass_params(self, tuning_cls))

        self.latest_map: OccupancyGrid | None = None
        self.map_seq = 0  # /map messages received; see waiting_for_fresh_map
        self.route_checked_seq = 0  # map_seq the active goal's route was checked on
        self.last_map_time = 0.0
        self.latest_map_info: MapInfo | None = None
        self.latest_global_costmap: OccupancyGrid | None = None
        self.latest_local_costmap: OccupancyGrid | None = None
        self.reset_session()
        self.clear_active_goal()
        self.get_logger().debug("ExplorerManagerNode ready.")

    def goal_within_costmap_bounds(self, xy: XY) -> bool:
        """True if xy maps inside the global costmap (None costmap ⇒ True).

        Goals outside it fail worldToMap -> NO_VALID_PATH (the SLAM /map can extend
        past the costmap); None costmap returns True so startup isn't blocked.
        """
        if self.latest_global_costmap is None:
            return True
        return costmap_cell_cost(self.latest_global_costmap, xy) is not None

    def goal_is_lethal(self, xy: XY) -> bool:
        """True if xy sits on a lethal/inscribed costmap cell (Nav2 would reject it).

        None cost (no costmap / out of bounds) is not lethal; bounds are checked by
        goal_within_costmap_bounds.
        """
        cost = costmap_cell_cost(self.latest_global_costmap, xy)
        is_lethal = cost is not None and cost >= LETHAL_THRESHOLD
        if is_lethal:
            self.get_logger().debug(
                f"Goal ({xy[0]:.3f}, {xy[1]:.3f}) on lethal costmap cell (cost={cost})."
            )
        return is_lethal

    def render_context(self, robot_xy: XY | None = None) -> RenderContext:
        return RenderContext(
            is_exploring=self.state == "EXPL",
            map_info=self.latest_map_info,
            robot_xy=robot_xy if robot_xy is not None else self.robot_xy_in_map(),
            blacklist=self.blacklist,
            goal_xy=self.current_goal_xy,
            params=self.params,
            patience=self.NO_TARGET_PATIENCE,
        )

    def call_hook(self, hook: str, *args, default=None):
        """Call optional hook: absent -> default, present -> called opaquely.
        Raises ValueError for a name not in OPTIONAL_HOOKS (a misspelt hook)."""
        if hook not in OPTIONAL_HOOKS:
            raise ValueError(f"unknown algorithm hook {hook!r}")
        fn = getattr(self.algorithm, hook, None)
        return fn(*args) if fn is not None else default

    def dump_exhaustion(self, robot_xy: XY):
        report = self.call_hook("exhaustion_report", self.render_context(robot_xy))
        if report is not None:
            self.get_logger().debug(report)

    def session_start_params(self) -> dict:
        """Node shared params merged with the algorithm's opaque session_params."""
        params: dict = {
            "timeout_base_s": self.GOAL_TIMEOUT_BASE_S,
            "timeout_speed_mps": self.GOAL_TIMEOUT_SPEED_MPS,
            "max_radius": self.params.max_explore_radius,
        }
        params.update(self.call_hook("session_params", default={}))
        return params

    def dump_failure_diagnostics(
        self,
        goal_xy: XY,
        robot_xy: XY | None,
        status: str,
        elapsed: float,
        nav2_error_code: int = 0,
        nav2_error_msg: str = "",
    ):
        report = self.call_hook("failure_report", self.render_context(robot_xy))
        self.get_logger().warning(
            format_failure_diagnostics(
                goal_xy,
                robot_xy,
                status,
                elapsed,
                self.goal_count,
                self.latest_global_costmap,
                self.latest_local_costmap,
                self.blacklist,
                nav2_error_code,
                nav2_error_msg,
                algorithm_report=report,
            )
        )
        # Dump diagnostics but do not halt: while frontiers remain the tick loop
        # blacklists the failed goal and reselects; NO_TARGETS_BLOCKED patience is
        # the real stop.

    def start_session(self, map_name: str = "") -> bool:
        """Begin an exploration session. Only from IDLE/DONE; returns False if a
        session is already running. `map_name` empty keeps the current map."""
        with self.session_lock:
            if self.state not in ("IDLE", "DONE"):
                return False
            if map_name:
                self.map_name = map_name
            self.reset_session()
            self.call_hook("start_session")
            self.start_tf()
            self.start_grids()
            # start_xy stays None here: the fresh TF buffer is still empty, so
            # it is captured on the first tick where map->base_footprint resolves.
            self.state = "EXPL"
        self.publish_status("EXPL")
        radius_note = (
            f", max_radius={self.params.max_explore_radius}m"
            if self.params.max_explore_radius > 0
            else ""
        )
        self.events.emit(
            "session_start",
            f"Exploration started, map {self.map_name}{radius_note}. "
            f"Telemetry: {self.telemetry.path}",
            map_name=self.map_name,
            start_xy=None,
            params=self.session_start_params(),
        )
        return True

    def on_explore_goal(self, goal_request) -> GoalResponse:
        if self.state == "EXPL" or self.active_goal_handle is not None:
            self.get_logger().warning("ExploreArea goal rejected: already exploring.")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_explore_cancel(self, goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def execute_explore(self, goal_handle):
        """Drive one exploration session for an ExploreArea goal. Blocks in this
        callback (its own thread under the MultiThreadedExecutor) publishing
        feedback while the 1Hz tick advances the session; the tick sets DONE +
        session_outcome, cancel maps to STOPPED."""
        self.active_goal_handle = goal_handle
        self.start_session(goal_handle.request.map_name)
        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self.session_outcome = ExploreArea.Result.STOPPED
                    self.stop_exploring("IDLE")
                    goal_handle.canceled()
                    return ExploreArea.Result(outcome=ExploreArea.Result.STOPPED)
                if self.state != "EXPL":
                    goal_handle.succeed()
                    return ExploreArea.Result(outcome=self.session_outcome)
                goal_handle.publish_feedback(self.explore_feedback())
                time.sleep(0.5)
            self.abort_at_shutdown(goal_handle)
            return ExploreArea.Result(outcome=self.session_outcome)
        finally:
            self.active_goal_handle = None

    def abort_at_shutdown(self, goal_handle):
        """Abort the ExploreArea goal after the context has shut down (I15).

        rclpy's `abort()` marks the goal terminal *before* it broadcasts the
        status. After SIGTERM/Ctrl-C the broadcast fails with RCLError, but the
        goal is already aborted, so catching it leaves no traceback and keeps
        rclpy from aborting it a second time.
        """
        try:
            goal_handle.abort()
        except RCLError:
            self.get_logger().debug(
                "ExploreArea goal aborted at shutdown; status not broadcast."
            )

    def explore_feedback(self) -> ExploreArea.Feedback:
        feedback = ExploreArea.Feedback()
        feedback.frontiers_remaining = int(
            self.call_hook("frontier_count", self.render_context(), default=0)
        )
        feedback.explored_area_m2 = float(self.explored_area_m2)
        goal_xy = self.current_goal_xy
        feedback.current_goal = (
            Point(x=goal_xy[0], y=goal_xy[1], z=0.0) if goal_xy is not None else Point()
        )
        return feedback

    def explore_tick(self):
        self.publish_status(self.state)
        self.publish_markers()
        if not self.tick_lock.acquire(blocking=False):
            return  # the previous tick is still running
        try:
            self.advance_session()
        finally:
            self.tick_lock.release()

    def advance_session(self):
        if self.state != "EXPL":
            return
        if self.start_xy is None:
            # Deferred from exploration_start: TF buffer was empty then.
            self.start_xy = self.robot_xy_in_map()
        if self.has_active_goal:
            # The next goal is only reconsidered when the current goal finishes
            # (reached, aborted, timed out, or abandoned: no route, no progress).
            self.check_goal_reachable()
            if self.has_active_goal:
                self.check_stuck()
            if self.has_active_goal:
                self.check_goal_timeout()
            return
        if self.waiting_for_fresh_map():
            return
        self.explored_area_m2 = self.known_area_m2(self.latest_map)
        self.find_and_send_goal()

    def begin_fresh_map_wait(self):
        self.fresh_map_wait = (self.map_seq, time.monotonic())
        self.events.emit(
            "start_occupied_wait",
            "Planner's map has the robot's own cell blocked — waiting for the "
            "next map before the next goal.",
            level="warning",
            max_wait_s=self.FRESH_MAP_WAIT_MAX_S,
        )

    def waiting_for_fresh_map(self) -> bool:
        """True while the next goal is held back for a map newer than the abort."""
        if self.fresh_map_wait is None:
            return False
        seq_at_abort, started = self.fresh_map_wait
        now = time.monotonic()
        has_new_map = self.map_seq > seq_at_abort
        if has_new_map and now - self.last_map_time >= self.FRESH_MAP_SETTLE_S:
            self.fresh_map_wait = None
            return False
        if now - started >= self.FRESH_MAP_WAIT_MAX_S:
            self.get_logger().warning(
                f"No new map within {self.FRESH_MAP_WAIT_MAX_S:.0f}s of a "
                "start-occupied abort — retrying anyway."
            )
            self.fresh_map_wait = None
            return False
        return True

    def known_area_m2(self, grid: OccupancyGrid | None) -> float:
        """Known-space area: cells >= 0 (free or occupied; -1 is unknown) times
        the cell area. 0.0 when no map yet."""
        if grid is None:
            return 0.0
        cell_area = grid.info.resolution * grid.info.resolution
        return sum(1 for cell in grid.data if cell >= 0) * cell_area

    def check_goal_reachable(self):
        """Drop the active goal when a newer map leaves no route to it.

        The goal is not blacklisted: the pick leaves out cells no path reaches, and
        may take this one again if a later map opens the way.
        """
        goal_xy, robot_xy = self.current_goal_xy, self.robot_xy_in_map()
        if self.map_seq == self.route_checked_seq or None in (goal_xy, robot_xy):
            return
        self.route_checked_seq = self.map_seq
        grid = self.latest_map
        ctx = ExploreContext(
            map_data=grid.data,
            map_info=map_info_of(grid),
            robot_xy=robot_xy,
            blacklist=self.blacklist,
            start_xy=self.start_xy,
            params=self.params,
        )
        if self.call_hook("is_goal_reachable", ctx, goal_xy, default=True):
            return
        if self.current_goal_xy != goal_xy:
            return  # Nav2 ended the goal on another thread meanwhile
        elapsed = round(time.monotonic() - self.goal_start_time, 1)
        self.goals_failed += 1
        self.write_goal_result(
            goal_xy, robot_xy, "unreachable", elapsed, "no route on the newest map"
        )
        self.cancel_active_goal()

    def check_stuck(self):
        # Abandon a no-progress goal before its timeout; blacklisting also
        # suppresses its blacklist_radius neighborhood so reselection avoids the wall.
        robot_xy = self.robot_xy_in_map()
        if robot_xy is None or self.current_goal_xy is None:
            return
        goal_dist = dist(robot_xy, self.current_goal_xy)
        moved = (
            dist(robot_xy, self.last_progress_xy)
            if self.last_progress_xy is not None
            else 0.0
        )
        if (
            self.best_dist_to_goal is None
            or goal_dist < self.best_dist_to_goal - self.STUCK_PROGRESS_EPS
            or moved > self.STUCK_MOVE_EPS
        ):
            self.best_dist_to_goal = (
                goal_dist
                if self.best_dist_to_goal is None
                else min(self.best_dist_to_goal, goal_dist)
            )
            self.last_progress_xy = robot_xy
            self.last_progress_time = time.monotonic()
            return
        if (time.monotonic() - self.last_progress_time) <= self.STUCK_T_S:
            return
        elapsed = round(time.monotonic() - self.goal_start_time, 1)
        self.goals_failed += 1
        self.write_goal_result(
            self.current_goal_xy,
            robot_xy,
            "stuck",
            elapsed,
            f"no progress for {self.STUCK_T_S}s — abandoning, blacklisting",
        )
        self.abandon_active_goal()
        self.note_stuck(robot_xy)

    def note_stuck(self, robot_xy: XY):
        # Wedge detector: stuck failures from the same pose mean the robot can't
        # move, so stop cleanly. Streak resets on a new stuck pose or a reached goal.
        same_pose = (
            self.stuck_streak_xy is not None
            and dist(robot_xy, self.stuck_streak_xy) <= self.STUCK_MOVE_EPS
        )
        self.stuck_streak = self.stuck_streak + 1 if same_pose else 1
        self.stuck_streak_xy = robot_xy
        if self.stuck_streak < self.WEDGED_STUCK_LIMIT:
            return
        self.events.emit(
            "wedged",
            f"Robot wedged: {self.stuck_streak} consecutive stuck goals from "
            f"({robot_xy[0]:.2f}, {robot_xy[1]:.2f}) — stopping exploration.",
            level="error",
            robot_xy=rounded(robot_xy),
            stuck_streak=self.stuck_streak,
            goals_sent=self.goal_count,
        )
        self.dump_exhaustion(robot_xy)
        # Frontiers remain but none is reachable from here: blocked, not done (I14).
        self.session_outcome = ExploreArea.Result.NO_TARGETS_BLOCKED
        self.stop_exploring("IDLE")

    def check_goal_timeout(self):
        # Caller guarantees an active goal (goal_start_time seeded in send_nav_goal).
        if (time.monotonic() - self.goal_start_time) <= self.goal_timeout_s:
            return
        elapsed = round(time.monotonic() - self.goal_start_time, 1)
        self.goals_failed += 1
        self.write_goal_result(
            self.current_goal_xy,
            self.robot_xy_in_map(),
            "timeout",
            elapsed,
            "cancelling, blacklisting",
        )
        self.abandon_active_goal()

    def write_decision(self, ctx: ExploreContext, goal_xy: XY):
        """Record what the pick was made from; a failed write must not stop a run."""
        record = encode_decision(
            ctx, self.goal_count, goal_xy, self.call_hook("decision_record", default={})
        )
        try:
            self.decisions.write(record)
        except OSError as error:
            self.get_logger().warning(f"Decision record not written: {error}")

    def find_and_send_goal(self):
        if self.latest_map is None:
            self.events.emit("no_frontier", reason="no_map")
            return
        robot_xy = self.robot_xy_in_map()
        if robot_xy is None:
            self.get_logger().warning(
                "TF map→base_footprint unavailable — waiting.",
                throttle_duration_sec=10.0,
            )
            self.events.emit("no_frontier", reason="no_tf")
            return
        grid = self.latest_map
        info = map_info_of(grid)
        self.latest_map_info = info
        # grid.data (array.array) is passed uncopied: every consumer is read-only
        # indexing/iteration, and a full-map list() copy per tick is pure waste.
        map_data = grid.data
        # Ask for a goal, re-asking past candidates the planner would reject (outside
        # costmap or lethal/inscribed). Checks run on the post-nudge candidate;
        # rejected is per-tick so a grown/cleared costmap re-evaluates fresh.
        rejected: set[XY] = set()
        self.last_rejected = []
        goal_xy = None
        decision = None
        ctx = None
        for _ in range(self.MAX_GOAL_ATTEMPTS):
            ctx = ExploreContext(
                map_data=map_data,
                map_info=info,
                robot_xy=robot_xy,
                blacklist=self.blacklist | rejected,
                start_xy=self.start_xy,
                params=self.params,
            )
            decision = self.algorithm.next_goal(ctx)
            if decision.outcome is not GoalOutcome.NEW_GOAL:
                break
            candidate = decision.xy
            if not self.goal_within_costmap_bounds(candidate):
                self.get_logger().debug(
                    f"Goal candidate ({candidate[0]:.3f}, {candidate[1]:.3f}) is "
                    "outside the global costmap — skipping to next candidate."
                )
                rejected.add(candidate)
                self.note_rejected(candidate, "outside_costmap")
                continue
            if self.goal_is_lethal(candidate):
                rejected.add(candidate)
                self.note_rejected(candidate, "lethal")
                continue
            goal_xy = candidate
            break
        if goal_xy is not None:
            self.no_target_count = 0
            self.send_nav_goal(goal_xy, robot_xy)
            if self.has_active_goal:
                self.write_decision(ctx, goal_xy)
                if self.snapshot_mode == "all":
                    self.write_snapshot("goal_sent", goal_xy, robot_xy)
            return
        # No goal: EXPLORED_DONE ends the session; anything else debounces.
        if decision is not None and decision.outcome is GoalOutcome.EXPLORED_DONE:
            self.end_session(robot_xy, ExploreArea.Result.EXPLORED_DONE)
            return
        self.handle_no_target(robot_xy, decision is not None and decision.is_settled)

    def end_session(self, robot_xy: XY, outcome: int):
        self.dump_exhaustion(robot_xy)
        self.session_outcome = outcome
        self.stop_exploring("DONE")

    def note_rejected(self, xy: XY, why: str):
        self.last_rejected.append(
            {
                "xy": rounded(xy),
                "why": why,
                "cost": costmap_cell_cost(self.latest_global_costmap, xy),
            }
        )

    def write_snapshot(self, trigger: str, goal_xy: XY | None, robot_xy: XY | None):
        """Record the map and global costmap; a failed write must not stop a run."""
        if self.snapshot_mode == "off":
            return
        record = encode_snapshot(
            stamp=datetime.now().isoformat(timespec="milliseconds"),
            trigger=trigger,
            goal_num=self.goal_count,
            goal_xy=goal_xy,
            robot_xy=robot_xy,
            blacklist=self.blacklist,
            rejected=self.last_rejected,
            map_grid=grid_from_msg(self.latest_map),
            costmap_grid=grid_from_msg(self.latest_global_costmap),
        )
        try:
            self.snapshots.write(record)
        except OSError as error:
            self.get_logger().warning(f"Snapshot not written: {error}")

    def handle_no_target(self, robot_xy: XY, is_settled: bool):
        """Count a tick with no goal; end the session when patience runs out.

        is_settled: every frontier left is one the explorer will never send, so
        the session ends EXPLORED_DONE. Otherwise the blacklist is cleared once
        for a retry, and the session then ends NO_TARGETS_BLOCKED.
        """
        self.no_target_count += 1
        # Only the first tick of a streak is important; the rest are telemetry.
        summary = (
            f"No usable frontier — waiting up to {self.NO_TARGET_PATIENCE} ticks."
            if self.no_target_count == 1
            else None
        )
        # "no_frontier" kept as a telemetry wire contract; rename is a migration.
        self.events.emit(
            "no_frontier",
            summary,
            reason="filtered",
            tick=self.no_target_count,
            patience=self.NO_TARGET_PATIENCE,
            blacklisted=len(self.blacklist),
            rejected=self.last_rejected,
            **self.call_hook("telemetry_extra", default={}),
        )
        # The streak's first tick, and the tick its patience runs out on.
        if self.no_target_count == 1:
            self.write_snapshot("no_target_first", None, robot_xy)
        if self.no_target_count >= self.NO_TARGET_PATIENCE:
            self.write_snapshot("no_target_last", None, robot_xy)
            if is_settled:
                self.end_session(robot_xy, ExploreArea.Result.EXPLORED_DONE)
                return
            # Clear the blacklist once in case the growing map reopened stale
            # entries; then give up.
            if not self.blacklist_cleared_once:
                self.events.emit(
                    "blacklist_cleared",
                    "Blocked: targets exist but all filtered — "
                    "clearing blacklist once and retrying.",
                    cleared=len(self.blacklist),
                )
                self.blacklist.clear()
                self.blacklist_cleared_once = True
                self.no_target_count = 0
                return
            self.end_session(robot_xy, ExploreArea.Result.NO_TARGETS_BLOCKED)

    def reset_session(self):
        self.state = "IDLE"
        self.session_outcome = ExploreArea.Result.EXPLORED_DONE
        self.blacklist: set[XY] = set()
        self.start_xy: XY | None = None
        self.no_target_count = 0
        self.blacklist_cleared_once = False
        self.goal_count = 0
        self.goals_reached = 0
        self.goals_failed = 0
        self.stuck_streak = 0
        self.stuck_streak_xy: XY | None = None
        self.fresh_map_wait: tuple[int, float] | None = None

    def clear_active_goal(self):
        self.goal_handle = None
        self.has_active_goal = False
        self.goal_start_time = None
        self.goal_timeout_s = None
        self.current_goal_xy = None
        # No-progress tracking (see check_stuck); set fresh in send_nav_goal.
        self.best_dist_to_goal = None
        self.last_progress_xy = None
        self.last_progress_time = None

    def abandon_active_goal(self):
        """Cancel + blacklist the active goal; shared by the stuck/timeout paths."""
        if self.current_goal_xy is not None:
            self.blacklist.add(self.current_goal_xy)
        self.cancel_active_goal()

    def cancel_active_goal(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.clear_active_goal()

    def write_goal_result(
        self,
        xy: XY | None,
        robot_xy: XY | None,
        status: str,
        elapsed: float,
        consequence: str = "",
    ):
        """Emit goal_result; anything but "reached" logs at WARN with consequence."""
        is_reached = status == "reached"
        summary = f"Goal #{self.goal_count} {status.upper()} after {elapsed}s" + (
            "." if is_reached else f" — {consequence}."
        )
        self.events.emit(
            "goal_result",
            summary,
            level="info" if is_reached else "warning",
            goal_num=self.goal_count,
            goal_xy=rounded(xy),
            status=status,
            elapsed_s=elapsed,
            robot_xy=rounded(robot_xy),
            blacklisted=len(self.blacklist),
        )
        if not is_reached:
            self.write_snapshot(f"goal_result:{status}", xy, robot_xy)

    def send_nav_goal(self, xy: XY, robot_xy: XY):
        if not self.nav_client.server_is_ready():
            self.get_logger().warning(
                "NavigateToPose server not ready — will retry.",
                throttle_duration_sec=10.0,
            )
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = xy[0]
        goal.pose.pose.position.y = xy[1]
        goal.pose.pose.orientation.w = 1.0
        self.has_active_goal = True
        self.goal_start_time = time.monotonic()
        self.current_goal_xy = xy
        self.route_checked_seq = self.map_seq
        self.goal_count += 1
        goal_dist = dist(xy, robot_xy)
        # The ceiling follows the drive, so a goal round a corner gets its time.
        path_m = self.call_hook("goal_path_m")
        travel_m = path_m if path_m is not None else goal_dist
        self.goal_timeout_s = (
            self.GOAL_TIMEOUT_BASE_S + travel_m / self.GOAL_TIMEOUT_SPEED_MPS
        )
        path_extra = {"path_m": round(path_m, 3)} if path_m is not None else {}
        # Seed no-progress tracking for check_stuck.
        self.best_dist_to_goal = goal_dist
        self.last_progress_xy = robot_xy
        self.last_progress_time = time.monotonic()
        # telemetry_extra rides along so per-goal algorithm state (e.g.
        # novelty_score) is visible on the goals themselves, not only on
        # no_frontier ticks.
        self.events.emit(
            "goal_sent",
            f"Goal #{self.goal_count}: ({xy[0]:.2f},{xy[1]:.2f})"
            f" dist={goal_dist:.2f}m blacklisted={len(self.blacklist)}",
            goal_num=self.goal_count,
            goal_xy=rounded(xy),
            dist_m=round(goal_dist, 3),
            **path_extra,
            timeout_s=round(self.goal_timeout_s, 1),
            robot_xy=rounded(robot_xy),
            blacklisted=len(self.blacklist),
            rejected=self.last_rejected,
            **self.call_hook("telemetry_extra", default={}),
        )
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(functools.partial(self.on_goal_accepted, xy=xy))

    def on_goal_accepted(self, future, xy: XY):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warning(
                f"Goal rejected at ({xy[0]:.2f}, {xy[1]:.2f}) — blacklisting."
            )
            self.blacklist.add(xy)
            # Full clear, not just has_active_goal: a dangling current_goal_xy /
            # goal_start_time showed the dead goal in status and markers until
            # the next tick overwrote it.
            self.clear_active_goal()
            robot_xy = self.robot_xy_in_map()
            self.dump_failure_diagnostics(xy, robot_xy, "rejected", 0.0)
            self.write_snapshot("goal_result:rejected", xy, robot_xy)
            return
        self.goal_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(functools.partial(self.on_goal_result, xy=xy))

    def on_goal_result(self, future, xy: XY):
        # Ignore stale callbacks. A goal canceled by the stuck/timeout watchdog or by
        # exploration_stop has already cleared its state; its late result must not run
        # against None goal_start_time or against a superseding goal's state.
        if (
            not self.has_active_goal
            or xy != self.current_goal_xy
            or self.goal_start_time is None
        ):
            return
        elapsed = round(time.monotonic() - self.goal_start_time, 1)
        self.clear_active_goal()
        result = future.result()
        robot_xy = self.robot_xy_in_map()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.goals_reached += 1
            self.stuck_streak = 0
            self.stuck_streak_xy = None
            self.write_goal_result(xy, robot_xy, "reached", elapsed)
            return
        self.goals_failed += 1
        status_name = GOAL_STATUS_NAMES.get(result.status, str(result.status))
        is_start_occupied = self.report_goal_failure(
            result, xy, robot_xy, status_name, elapsed
        )
        consequence = (
            "start occupied, not blacklisting" if is_start_occupied else "blacklisting"
        )
        self.write_goal_result(xy, robot_xy, status_name, elapsed, consequence)
        if not is_start_occupied:
            # Blacklist failures only: blacklisting reached goals killed live
            # frontier cells around each success and ended sessions early.
            self.blacklist.add(xy)
        else:
            # The robot's own cell is blocked: another goal can't fix that, so
            # count it toward the wedge stop instead of blacklisting (I14).
            if robot_xy is not None:
                self.note_stuck(robot_xy)
            if self.state == "EXPL":  # not already ended as wedged
                self.begin_fresh_map_wait()

    def report_goal_failure(
        self, result, xy: XY, robot_xy: XY | None, status_name: str, elapsed: float
    ) -> bool:
        """Dump diagnostics for a failed goal; return whether Nav2 reported
        START_OCCUPIED (the robot's start cell, not the goal, is the problem)."""
        is_aborted = result.status == GoalStatus.STATUS_ABORTED
        is_start_occupied = (
            is_aborted
            and result.result.error_code == ComputePathToPose.Result.START_OCCUPIED
        )
        if is_aborted:
            self.dump_failure_diagnostics(
                xy,
                robot_xy,
                status_name,
                elapsed,
                nav2_error_code=result.result.error_code,
                nav2_error_msg=result.result.error_msg,
            )
        return is_start_occupied

    def stop_exploring(self, new_state: str):
        # A session ends once: the tick and the action's cancel path run on
        # different threads and may both get here (I29). The teardown stays
        # inside the lock so a session started meanwhile waits for it (I34).
        with self.session_lock:
            if self.state != "EXPL":
                return
            self.state = new_state
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
                self.goal_handle = None
            self.has_active_goal = False
            self.stop_tf()
            self.stop_grids()
            self.publish_status(new_state)
            self.write_session_end(new_state)
            self.request_map_save()

    def request_map_save(self):
        # Saved here, while the stack is up: the save at shutdown races
        # slam_toolbox's own exit. slam_manager reports how the save ended.
        if not self.save_map_client.service_is_ready():
            self.get_logger().warning(
                "save_map service not available — map not saved at session end."
            )
            return
        self.save_map_client.call_async(Trigger.Request())

    def write_session_end(self, reason: str):
        outcome = OUTCOME_NAMES[self.session_outcome]
        frontiers_left = self.call_hook("frontiers_left")
        left_note = f", {frontiers_left} frontiers left" if frontiers_left else ""
        self.events.emit(
            "session_end",
            f"Exploration ended: {outcome}, {self.goals_reached} of "
            f"{self.goal_count} goals reached{left_note} ({reason}).",
            reason=reason,
            outcome=outcome,
            goals_sent=self.goal_count,
            reached=self.goals_reached,
            failed=self.goals_failed,
            frontiers_left=frontiers_left,
        )

    def start_tf(self):
        # Create the TF listener on demand (see __init__ note). Buffer needs a
        # moment to fill; first lookups may return None and retry next tick.
        if self.tf_listener is not None:
            return
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def stop_tf(self):
        # Tear down the listener so an idle node deserializes no /tf. Destroy the
        # subscriptions it registered on this node (attr names guarded for distro
        # differences), then drop the buffer.
        if self.tf_listener is None:
            return
        for attr in ("tf_sub", "tf_static_sub"):
            sub = getattr(self.tf_listener, attr, None)
            if sub is not None:
                self.destroy_subscription(sub)
        self.tf_listener = None
        self.tf_buffer = None

    def start_grids(self):
        # Standing grid subscriptions on demand (see __init__ note); the
        # callbacks just cache the latest message, no blocking read.
        if self.map_sub is not None:
            return
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            "/map",
            self.on_map,
            qos_profile=self.map_qos,
        )
        self.global_costmap_sub = self.create_subscription(
            OccupancyGrid,
            "/global_costmap/costmap",
            self.on_global_costmap,
            qos_profile=self.map_qos,
        )
        self.local_costmap_sub = self.create_subscription(
            OccupancyGrid,
            "/local_costmap/costmap",
            self.on_local_costmap,
            qos_profile=self.map_qos,
        )

    def stop_grids(self):
        # Tear down so an idle node deserializes no grid traffic.
        if self.map_sub is None:
            return
        self.destroy_subscription(self.map_sub)
        self.destroy_subscription(self.global_costmap_sub)
        self.destroy_subscription(self.local_costmap_sub)
        self.map_sub = None
        self.global_costmap_sub = None
        self.local_costmap_sub = None

    def on_map(self, msg: OccupancyGrid):
        self.latest_map = msg
        self.map_seq += 1
        self.last_map_time = time.monotonic()

    def on_global_costmap(self, msg: OccupancyGrid):
        self.latest_global_costmap = msg

    def on_local_costmap(self, msg: OccupancyGrid):
        self.latest_local_costmap = msg

    def robot_xy_in_map(self) -> XY | None:
        if self.tf_buffer is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(
                "map", "base_footprint", rclpy.time.Time()
            )
            trans = tf.transform.translation
            return (trans.x, trans.y)
        except (
            tf2_ros.LookupException,
            tf2_ros.ExtrapolationException,
            tf2_ros.ConnectivityException,
        ):
            return None

    def publish_markers(self):
        """Optional hook: turn the algorithm's MarkerSpec into RViz markers."""
        spec = self.call_hook("marker_spec", self.render_context())
        if spec is not None:
            now = self.get_clock().now().to_msg()
            self.marker_pub.publish(build_explore_markers(now, spec))

    def publish_status(self, status: str):
        robot_xy = self.robot_xy_in_map()
        data: dict = {
            "state": status,
            "reached": self.goals_reached,
            "failed": self.goals_failed,
        }
        if status == "EXPL":
            data["goal_num"] = self.goal_count
            data["blacklisted"] = len(self.blacklist)
            # "no_frontier_ticks" kept as a status wire contract; rename is a migration.
            data["no_frontier_ticks"] = self.no_target_count
            has_goal = self.current_goal_xy is not None and robot_xy is not None
            if has_goal:
                gx, gy = self.current_goal_xy
                data["goal_xy"] = [round(gx, 2), round(gy, 2)]
                data["dist_m"] = round(dist(self.current_goal_xy, robot_xy), 2)
                data["elapsed_s"] = (
                    round(time.monotonic() - self.goal_start_time, 1)
                    if self.goal_start_time
                    else None
                )
        msg = String()
        msg.data = json.dumps(data)
        self.status_pub.publish(msg)


def main():
    rclpy.init()
    node = ExplorerManagerNode()
    # MultiThreadedExecutor so the blocking ExploreArea execute callback and the
    # 1Hz explore tick (both in the reentrant group) run concurrently.
    executor = MultiThreadedExecutor()
    try:
        rclpy.spin(node, executor)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C or the launcher's SIGTERM: a normal stop
    finally:
        # stop_exploring owns session_end for normally-ended sessions; only an
        # interrupted active session needs the shutdown record here.
        if node.state == "EXPL":
            node.session_outcome = ExploreArea.Result.STOPPED
            node.write_session_end("shutdown")
        node.telemetry.close()
        node.decisions.close()
        node.snapshots.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
