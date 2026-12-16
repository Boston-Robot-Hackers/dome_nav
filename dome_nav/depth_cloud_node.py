#!/usr/bin/env python3
# depth_cloud_node.py — point clouds from the small depth image, for low obstacles
# Author: Pito Salas and Claude Code
# Version: 3
# Created: 2026-12-11
# Updated: 2026-12-15
# Open Source Under MIT license
"""Publish two clouds from dome_vision's small depth image (F37).

- `/dome_nav/depth_points`: every second reading of every second row. The local
  costmap clears with it.
- `/dome_nav/depth_marks`: only the readings inside the marking band that had
  another within `steady_tolerance_m` of the same place in the room in each of
  the last `frames_in_a_row` frames, and that form a patch showing at least
  `min_patch_area_cm2` of surface. The costmap marks with it. The defaults are
  from recordings (F37's results file): a can seen by a turning robot shows
  about 15 cm2, so 25 would drop it.

The split is what removes the stray marks on an empty floor without letting
the filter erase a real object: see `dome_nav.depth_filter`.

The filter sees every image in full, but less is sent: only every
`publish_every`-th result of each kind, and one mark per MARK_SPACING_M cube. Nav2
takes both clouds through one small network buffer that it shares with the robot's
position, and the full clouds were bigger than that buffer (I42).

The band (`min_height_m`, `max_height_m`, `max_range_m`) repeats the limits
of the costmap's marking source, `depth_mark`; keep the two the same.

The camera's pose over the floor comes from TF once (it is a fixed mount). Until
both it and the camera info have arrived, images are dropped with a warning.

The camera's pose in the room is needed for every image, and arrives 10 to 70 ms
after the image does. So the newest image's readings wait in `waiting_readings`
until a timer finds the pose there. If the next image comes first it takes the
place of the one waiting, which then marks nothing. A lookup that blocks would
need a second thread, and that took 69% of a core instead of 28%.
"""

import numpy as np
import rclpy
import tf2_ros
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header

from dome_nav.depth_filter import (
    CameraModel,
    MarkingBand,
    SteadyPlaces,
    heights_m,
    is_in_band,
    is_in_solid_patch,
    one_per_cell,
    optical_points_m,
    rotation_matrix,
)

XYZ_FIELDS = [
    PointField(name=axis, offset=4 * i, datatype=PointField.FLOAT32, count=1)
    for i, axis in enumerate("xyz")
]
POINT_BYTES = 12
POSE_CHECK_PERIOD_S = 0.02
# Clearing readings are then 2.6 cm apart at 1.5 m, still two to a costmap cell.
CLEARING_STEP = 2
# Half the costmap's 5 cm cell. Cubes are laid out in the room frame, as its cells
# are, so a cell that had any mark keeps one.
MARK_SPACING_M = 0.025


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
        self.room_frame = self.declare_parameter("room_frame", "odom").value
        self.band = MarkingBand(
            self.declare_parameter("min_height_m", 0.04).value,
            self.declare_parameter("max_height_m", 0.30).value,
            self.declare_parameter("max_range_m", 1.5).value,
        )
        self.steady_places = SteadyPlaces(
            self.declare_parameter("frames_in_a_row", 5).value,
            self.declare_parameter("steady_tolerance_m", 0.03).value,
        )
        min_patch_area_cm2 = self.declare_parameter("min_patch_area_cm2", 10.0).value
        self.min_patch_area_m2 = min_patch_area_cm2 / 10_000
        self.publish_every = self.declare_parameter("publish_every", 1).value
        self.image_count = 0
        self.filtered_count = 0
        self.camera: CameraModel | None = None
        self.floor_directions: np.ndarray | None = None
        self.camera_height_m = 0.0
        # The newest image's header and its (N, 3) readings inside the marking band.
        self.waiting_readings: tuple[Header, np.ndarray] | None = None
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
        # Runs only while readings wait.
        self.pose_timer = self.create_timer(
            POSE_CHECK_PERIOD_S, self.mark_when_posed, autostart=False
        )

    def on_camera_info(self, msg: CameraInfo) -> None:
        self.camera = CameraModel(msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def has_camera_pose(self, camera_frame: str) -> bool:
        if self.floor_directions is not None:
            return True
        if not self.tf_buffer.can_transform(self.floor_frame, camera_frame, Time()):
            return False
        pose = self.tf_buffer.lookup_transform(
            self.floor_frame, camera_frame, Time()
        ).transform
        turn = pose.rotation
        self.floor_directions = rotation_matrix((turn.x, turn.y, turn.z, turn.w))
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
        heights = heights_m(points_m, self.floor_directions[2], self.camera_height_m)
        if self.image_count % self.publish_every == 0:
            sparse = (slice(None, None, CLEARING_STEP),) * 2
            has_reading = depth_mm[sparse] > 0
            self.pub_points.publish(
                cloud_message(msg.header, points_m[sparse][has_reading])
            )
        self.image_count += 1
        if self.waiting_readings is not None:
            self.get_logger().warning(
                f"depth image marks nothing: no pose in {self.room_frame} for it yet",
                throttle_duration_sec=5.0,
            )
        in_band = is_in_band(points_m, heights, self.band)
        self.waiting_readings = (msg.header, points_m[in_band])
        self.pose_timer.reset()

    def mark_when_posed(self) -> None:
        """Publish the waiting readings' marks once the camera's pose is known."""
        header, points_m = self.waiting_readings
        frames_and_time = (
            self.room_frame,
            header.frame_id,
            Time.from_msg(header.stamp),
        )
        if not self.tf_buffer.can_transform(*frames_and_time):
            return
        self.waiting_readings = None
        self.pose_timer.cancel()
        pose = self.tf_buffer.lookup_transform(*frames_and_time).transform
        turn, shift = pose.rotation, pose.translation
        camera_to_room = rotation_matrix((turn.x, turn.y, turn.z, turn.w))
        room_points_m = points_m @ camera_to_room.T + [shift.x, shift.y, shift.z]
        is_steady = self.steady_places.update(room_points_m)
        self.filtered_count += 1
        if (self.filtered_count - 1) % self.publish_every != 0:
            return
        steady_points_m = points_m[is_steady]
        is_solid = is_in_solid_patch(
            steady_points_m, self.floor_directions, self.camera, self.min_patch_area_m2
        )
        kept = one_per_cell(room_points_m[is_steady][is_solid], MARK_SPACING_M)
        self.pub_marks.publish(cloud_message(header, steady_points_m[is_solid][kept]))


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
