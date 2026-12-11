#!/usr/bin/env python3
# floor_clutter_node.py — clutter on the floor, from the colour image, for Nav2
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-11
# Updated: 2026-12-11
# Open Source Under MIT license
"""Publish where the floor just ahead is cluttered and where it is clean (F54).

- `marks`: one floor point per cluttered block. The costmap's `clutter_layer`
  marks with it.
- `clear`: one per clean block with no clutter nearer. The layer clears with it.
- `overlay/compressed`: the image with clutter in red, for a person. Drawn
  only while something subscribes.

Both clouds are published for every judged image, empty or not. The rule is in
`dome_nav.floor_clutter`. The camera's pose comes from TF once (it is a fixed
mount); until it and the camera info have arrived, images are dropped with a
warning.
"""

import cv2
import numpy as np
import rclpy
import tf2_ros
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, PointCloud2

from dome_nav.depth_cloud_node import cloud_message
from dome_nav.depth_filter import CameraModel
from dome_nav.floor_clutter import (
    ClutterRule,
    FloorZone,
    block_features,
    clear_blocks,
    clutter_blocks,
    floor_zone,
    rotation_matrix,
)

RED_BGR = (0, 0, 255)
GREEN_BGR = (0, 255, 0)


def overlay_image(
    image_bgr: np.ndarray, top_row: int, is_clutter: np.ndarray, block_px: int
) -> np.ndarray:
    """The image with clutter tinted red and a green line at the far limit."""
    tinted = image_bgr.copy()
    for row, column in np.argwhere(is_clutter):
        left, top = int(column) * block_px, top_row + int(row) * block_px
        cv2.rectangle(
            tinted, (left, top), (left + block_px, top + block_px), RED_BGR, -1
        )
    blended = cv2.addWeighted(tinted, 0.5, image_bgr, 0.5, 0)
    cv2.line(blended, (0, top_row), (image_bgr.shape[1], top_row), GREEN_BGR, 1)
    return blended


class FloorClutterNode(Node):
    def __init__(self):
        super().__init__("floor_clutter")
        self.floor_frame = self.declare_parameter("floor_frame", "base_footprint").value
        self.max_range_m = self.declare_parameter("max_range_m", 0.7).value
        max_rate_hz = self.declare_parameter("max_rate_hz", 4.0).value
        self.min_period_ns = int(1e9 / max_rate_hz)
        self.rule = ClutterRule(
            min_clutter_blocks=self.declare_parameter("min_clutter_blocks", 5).value
        )
        self.camera: CameraModel | None = None
        self.camera_image_shape = (0, 0)
        self.zone: FloorZone | None = None
        self.last_judged_ns = 0
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub_marks = self.create_publisher(
            PointCloud2, "marks", qos_profile_sensor_data
        )
        self.pub_clear = self.create_publisher(
            PointCloud2, "clear", qos_profile_sensor_data
        )
        self.pub_overlay = self.create_publisher(
            CompressedImage, "overlay/compressed", qos_profile_sensor_data
        )
        self.create_subscription(
            CameraInfo, "camera_info", self.on_camera_info, qos_profile_sensor_data
        )
        self.create_subscription(
            CompressedImage, "image", self.on_image, qos_profile_sensor_data
        )

    def on_camera_info(self, msg: CameraInfo) -> None:
        self.camera = CameraModel(msg.k[0], msg.k[4], msg.k[2], msg.k[5])
        self.camera_image_shape = (msg.height, msg.width)

    def has_zone(self, camera_frame: str) -> bool:
        if self.zone is not None:
            return True
        if self.camera is None or not self.tf_buffer.can_transform(
            self.floor_frame, camera_frame, Time()
        ):
            return False
        pose = self.tf_buffer.lookup_transform(
            self.floor_frame, camera_frame, Time()
        ).transform
        turn, position = pose.rotation, pose.translation
        self.zone = floor_zone(
            self.camera_image_shape,
            self.camera,
            np.array([position.x, position.y, position.z]),
            rotation_matrix((turn.x, turn.y, turn.z, turn.w)),
            self.max_range_m,
            self.rule,
        )
        self.get_logger().debug(
            f"judging the floor out to {self.max_range_m} m,"
            f" image rows {self.zone.top_row} and down"
        )
        return True

    def on_image(self, msg: CompressedImage) -> None:
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self.last_judged_ns < self.min_period_ns:
            return
        if not self.has_zone(msg.header.frame_id):
            self.get_logger().warning(
                "image dropped: no camera info or camera pose yet",
                throttle_duration_sec=5.0,
            )
            return
        self.last_judged_ns = now_ns
        image_bgr = cv2.imdecode(
            np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR
        )
        if image_bgr is None or image_bgr.shape[:2] != self.camera_image_shape:
            raise ValueError(
                f"image is not a {self.camera_image_shape} picture: {msg.format}"
            )
        is_clutter = clutter_blocks(
            block_features(image_bgr, self.zone.top_row, self.rule.block_px), self.rule
        )
        points_m = self.zone.block_points_m
        self.pub_marks.publish(cloud_message(msg.header, points_m[is_clutter]))
        self.pub_clear.publish(
            cloud_message(msg.header, points_m[clear_blocks(is_clutter)])
        )
        if self.pub_overlay.get_subscription_count() > 0:
            self.publish_overlay(msg, image_bgr, is_clutter)

    def publish_overlay(
        self, msg: CompressedImage, image_bgr: np.ndarray, is_clutter: np.ndarray
    ) -> None:
        picture = overlay_image(
            image_bgr, self.zone.top_row, is_clutter, self.rule.block_px
        )
        _, jpeg = cv2.imencode(".jpg", picture, [cv2.IMWRITE_JPEG_QUALITY, 80])
        self.pub_overlay.publish(
            CompressedImage(header=msg.header, format="jpeg", data=jpeg.tobytes())
        )


def main():
    rclpy.init()
    node = FloorClutterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
