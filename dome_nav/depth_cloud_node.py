#!/usr/bin/env python3
# depth_cloud_node.py — point clouds from the small depth image, for low obstacles
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-11
# Updated: 2026-12-11
# Open Source Under MIT license
"""Publish two clouds from dome_vision's small depth image (F37).

- `/dome_nav/depth_points`: every reading. The local costmap clears with it.
- `/dome_nav/depth_marks`: only the readings that have been inside the
  marking band in the same pixel for `frames_in_a_row` frames. The costmap
  marks with it.

The split is what removes the stray marks on an empty floor without letting
the filter erase a real object: see `dome_nav.depth_filter`.

The band (`min_height_m`, `max_height_m`, `max_range_m`) repeats the limits
of the costmap's marking source, `depth_mark`; keep the two the same.

The camera's pose comes from TF once (it is a fixed mount). Until both it and
the camera info have arrived, images are dropped with a warning.
"""

import numpy as np
import rclpy
import tf2_ros
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

from dome_nav.depth_filter import (
    CameraModel,
    MarkingBand,
    SteadyMarks,
    heights_m,
    is_in_band,
    optical_points_m,
    up_axis,
)

XYZ_FIELDS = [
    PointField(name=axis, offset=4 * i, datatype=PointField.FLOAT32, count=1)
    for i, axis in enumerate("xyz")
]
POINT_BYTES = 12


def cloud_message(header, points_m: np.ndarray) -> PointCloud2:
    """An unordered xyz cloud from an (N, 3) float32 array."""
    return PointCloud2(
        header=header,
        height=1,
        width=len(points_m),
        fields=XYZ_FIELDS,
        is_bigendian=False,
        point_step=POINT_BYTES,
        row_step=POINT_BYTES * len(points_m),
        data=points_m.astype(np.float32).tobytes(),
        is_dense=True,
    )


class DepthCloudNode(Node):
    def __init__(self):
        super().__init__("depth_cloud")
        self.floor_frame = self.declare_parameter("floor_frame", "base_footprint").value
        self.band = MarkingBand(
            self.declare_parameter("min_height_m", 0.04).value,
            self.declare_parameter("max_height_m", 0.30).value,
            self.declare_parameter("max_range_m", 1.5).value,
        )
        self.steady_marks = SteadyMarks(
            self.declare_parameter("frames_in_a_row", 3).value
        )
        self.camera: CameraModel | None = None
        self.up: np.ndarray | None = None
        self.camera_height_m = 0.0
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub_points = self.create_publisher(
            PointCloud2, "points", qos_profile_sensor_data
        )
        self.pub_marks = self.create_publisher(
            PointCloud2, "marks", qos_profile_sensor_data
        )
        self.create_subscription(CameraInfo, "camera_info", self.on_camera_info, 1)
        self.create_subscription(Image, "image", self.on_image, qos_profile_sensor_data)

    def on_camera_info(self, msg: CameraInfo) -> None:
        self.camera = CameraModel(msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def has_camera_pose(self, camera_frame: str) -> bool:
        if self.up is not None:
            return True
        if not self.tf_buffer.can_transform(self.floor_frame, camera_frame, Time()):
            return False
        pose = self.tf_buffer.lookup_transform(
            self.floor_frame, camera_frame, Time()
        ).transform
        turn = pose.rotation
        self.up = up_axis((turn.x, turn.y, turn.z, turn.w))
        self.camera_height_m = pose.translation.z
        return True

    def on_image(self, msg: Image) -> None:
        if msg.encoding != "16UC1":
            raise ValueError(f"depth image must be 16UC1 (mm), got {msg.encoding}")
        if self.camera is None or not self.has_camera_pose(msg.header.frame_id):
            self.get_logger().warning(
                "depth image dropped: no camera info or camera pose yet",
                throttle_duration_sec=5.0,
            )
            return
        depth_mm = np.frombuffer(msg.data, dtype=np.uint16).reshape(
            msg.height, msg.width
        )
        points_m = optical_points_m(depth_mm, self.camera)
        heights = heights_m(points_m, self.up, self.camera_height_m)
        may_mark = self.steady_marks.update(is_in_band(points_m, heights, self.band))
        self.pub_points.publish(cloud_message(msg.header, points_m[depth_mm > 0]))
        self.pub_marks.publish(cloud_message(msg.header, points_m[may_mark]))


def main():
    rclpy.init()
    node = DepthCloudNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
