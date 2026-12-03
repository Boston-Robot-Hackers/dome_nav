#!/usr/bin/env python3
# critic_band_test — does MPPI stall on goals 0.5-1.4 m away? (I21 experiment)
# Author: Pito Salas
# Version: 1
# Created: 2026-12-02
# Updated: 2026-12-02
# Open Source Under MIT license
"""Send straight-ahead NavigateToPose goals from a standstill and time them.

Theory under test: with PathFollowCritic.threshold_to_consider at 1.4 and
GoalCritic's at 0.5, no MPPI critic rewards progress while the robot is
0.5-1.4 m from its goal, so a robot there crawls, and stalls when the path
also carries costmap cost.

The start pose and heading are taken once and define a line. Each "out" leg
sends the robot a set distance along that line from wherever it stands; the
"back" leg returns it past the start by the goal tolerance, so it ends near
the start. Only the out legs are the measurement. Every out goal is checked
with the planner before the robot moves. The threshold is set on the running
controller first, so one launch serves both settings.

The robot says what it is about to do and how each leg ended, when the
launch includes voice (`vo`); without it the announcements go unheard.

Needs drivers, SLAM and Nav2 up, no explorer, and clear floor along the line
for the longest distance plus half a metre. To test with cost on the path,
start parallel to a wall with the robot's centre about 0.4 m from it.
"""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from dome_voice_msgs.msg import Announcement
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

THRESHOLD_PARAM = "FollowPath.PathFollowCritic.threshold_to_consider"
MOVING_SPEED_MPS = 0.05
LEG_TIMEOUT_S = 25.0
SETTLE_S = 2.0
SPEECH_PAUSE_S = 3.0
GOAL_TOLERANCE_M = 0.5
STATUS_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: "reached",
    GoalStatus.STATUS_ABORTED: "aborted",
    GoalStatus.STATUS_CANCELED: "timeout",
}


def pose_stamped(node: Node, x_m: float, y_m: float, yaw_rad: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x = x_m
    pose.pose.position.y = y_m
    pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
    pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
    return pose


class BandTest(Node):
    def __init__(self):
        super().__init__("critic_band_test")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.navigate = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.planner = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.set_params = self.create_client(
            SetParameters, "/controller_server/set_parameters"
        )
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.announcements = self.create_publisher(Announcement, "/announcement", 10)
        self.announcement_count = 0
        self.speed_mps = 0.0

    def say(self, text: str) -> None:
        """Speak a line and wait long enough for it to be heard."""
        self.announcement_count += 1
        announcement = Announcement()
        announcement.text = text
        announcement.priority = Announcement.PRIORITY_STATUS
        announcement.stamp = self.get_clock().now().to_msg()
        announcement.source = "critic_band_test"
        announcement.dedup_key = f"band-test-{self.announcement_count}"
        self.announcements.publish(announcement)
        self.wait(SPEECH_PAUSE_S)

    def on_odom(self, odom: Odometry) -> None:
        self.speed_mps = abs(odom.twist.twist.linear.x)

    def wait(self, seconds: float) -> None:
        end_time = time.monotonic() + seconds
        while time.monotonic() < end_time:
            rclpy.spin_once(self, timeout_sec=0.05)

    def set_threshold(self, threshold_m: float) -> None:
        if not self.set_params.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("controller_server parameter service not available")
        value = ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=threshold_m
        )
        request = SetParameters.Request(
            parameters=[Parameter(name=THRESHOLD_PARAM, value=value)]
        )
        future = self.set_params.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        results = future.result().results
        if not results[0].successful:
            raise RuntimeError(f"{THRESHOLD_PARAM} rejected: {results[0].reason}")

    def robot_pose(self) -> tuple[float, float, float]:
        """Robot (x, y, yaw) in the map frame."""
        self.wait(0.5)
        transform = self.tf_buffer.lookup_transform(
            "map", "base_footprint", Time(), timeout=Duration(seconds=5.0)
        ).transform
        rotation = transform.rotation
        yaw_rad = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y**2 + rotation.z**2),
        )
        return transform.translation.x, transform.translation.y, yaw_rad

    def is_plannable(self, goal_x_m: float, goal_y_m: float, yaw_rad: float) -> bool:
        """True when the planner finds a path from the robot to the goal."""
        goal = ComputePathToPose.Goal(
            goal=pose_stamped(self, goal_x_m, goal_y_m, yaw_rad), use_start=False
        )
        send_future = self.planner.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        result_future = send_future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=10.0)
        return len(result_future.result().result.path.poses) > 0

    def run_leg(self, goal_x_m: float, goal_y_m: float, yaw_rad: float) -> dict:
        """Drive to one goal; return timing and outcome for the leg."""
        start_x_m, start_y_m, start_yaw_rad = self.robot_pose()
        bearing_rad = math.atan2(goal_y_m - start_y_m, goal_x_m - start_x_m)
        heading_error_rad = math.remainder(bearing_rad - start_yaw_rad, math.tau)
        goal = NavigateToPose.Goal(pose=pose_stamped(self, goal_x_m, goal_y_m, yaw_rad))
        send_future = self.navigate.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            raise RuntimeError("NavigateToPose goal rejected")
        result_future = goal_handle.get_result_async()
        sent_time = time.monotonic()
        first_move_s = None
        top_speed_mps = 0.0
        while not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            elapsed_s = time.monotonic() - sent_time
            top_speed_mps = max(top_speed_mps, self.speed_mps)
            if first_move_s is None and self.speed_mps > MOVING_SPEED_MPS:
                first_move_s = elapsed_s
            if elapsed_s > LEG_TIMEOUT_S:
                cancel_future = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=5.0)
                rclpy.spin_until_future_complete(self, result_future, timeout_sec=5.0)
                break
        elapsed_s = time.monotonic() - sent_time
        status = result_future.result().status if result_future.done() else None
        end_x_m, end_y_m, _ = self.robot_pose()
        travelled_m = math.hypot(end_x_m - start_x_m, end_y_m - start_y_m)
        return {
            "start_dist_m": round(
                math.hypot(goal_x_m - start_x_m, goal_y_m - start_y_m), 2
            ),
            "heading_error_deg": round(math.degrees(heading_error_rad)),
            "first_move_s": None if first_move_s is None else round(first_move_s, 1),
            "top_speed_mps": round(top_speed_mps, 2),
            "elapsed_s": round(elapsed_s, 1),
            "travelled_m": round(travelled_m, 2),
            "avg_speed_mps": round(travelled_m / elapsed_s, 3),
            "status": STATUS_NAMES.get(status, f"status {status}"),
        }


def leg_summary(row: dict) -> str:
    """One spoken sentence for how a leg ended."""
    travelled_cm = round(row["travelled_m"] * 100)
    seconds = round(row["elapsed_s"])
    if row["status"] == "reached":
        return f"Reached in {seconds} seconds, after {travelled_cm} centimetres."
    if row["status"] == "timeout":
        return f"Gave up at {seconds} seconds, after {travelled_cm} centimetres."
    return f"Navigation {row['status']}, after {travelled_cm} centimetres."


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--threshold", type=float, required=True)
    parser.add_argument("--label", required=True, help="e.g. open or wall")
    parser.add_argument("--distances", type=float, nargs="+", default=[1.0, 1.2, 1.4])
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument(
        "--out", type=Path, default=Path.home() / "critic_band_test.jsonl"
    )
    args = parser.parse_args()

    rclpy.init()
    node = BandTest()
    node.set_threshold(args.threshold)
    for client in (node.navigate, node.planner):
        if not client.wait_for_server(timeout_sec=20.0):
            raise RuntimeError("Nav2 action servers not available")
    home_x_m, home_y_m, home_yaw_rad = node.robot_pose()
    along_x, along_y = math.cos(home_yaw_rad), math.sin(home_yaw_rad)
    farthest_m = max(args.distances) + GOAL_TOLERANCE_M
    if not node.is_plannable(
        home_x_m + farthest_m * along_x, home_y_m + farthest_m * along_y, home_yaw_rad
    ):
        raise RuntimeError(f"no path to the point {farthest_m:.1f} m ahead; move it")
    print(f"{args.label}, threshold {args.threshold} m, line clear to {farthest_m} m")
    pair_count = args.repeats * len(args.distances)
    node.say(f"Band test. Threshold {args.threshold}. {pair_count} trips out and back.")
    pair_number = 0
    with args.out.open("a") as out_file:
        for _ in range(args.repeats):
            for distance_m in args.distances:
                pair_number += 1
                here_x_m, here_y_m, _ = node.robot_pose()
                legs = {
                    "out": (
                        here_x_m + distance_m * along_x,
                        here_y_m + distance_m * along_y,
                    ),
                    "back": (
                        home_x_m - GOAL_TOLERANCE_M * along_x,
                        home_y_m - GOAL_TOLERANCE_M * along_y,
                    ),
                }
                intros = {
                    "out": f"Trip {pair_number}. Forward {distance_m} metres.",
                    "back": "Returning to the start.",
                }
                for leg_name, (goal_x_m, goal_y_m) in legs.items():
                    node.say(intros[leg_name])
                    row = node.run_leg(goal_x_m, goal_y_m, home_yaw_rad)
                    row.update(
                        threshold_m=args.threshold,
                        label=args.label,
                        leg=leg_name,
                        asked_m=distance_m,
                    )
                    print(json.dumps(row))
                    out_file.write(json.dumps(row) + "\n")
                    out_file.flush()
                    node.say(leg_summary(row))
                    node.wait(SETTLE_S)
    node.say("Band test finished.")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
