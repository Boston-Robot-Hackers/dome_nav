#!/usr/bin/env python3
# test_depth_cloud_node.py — what the depth cloud node marks on made-up floors
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-12-14
# Updated: 2026-12-15
# Open Source Under MIT license
"""The node is fed images of a floor with boxes and the robot's pose, through TF.

Nothing is published: both publishers are replaced, and the node is never spun.
"""

import math
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
import pytest
import rclpy
import yaml
from builtin_interfaces.msg import Time
from depth_scene import (
    COLUMNS,
    FOCAL_PX,
    ROWS,
    Box,
    RobotPose,
    camera_to_room,
    depth_image_mm,
)
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image

from dome_nav.depth_cloud_node import DepthCloudNode

CONFIG = Path(__file__).parent.parent / "config" / "nav2_params_explore_real.yaml"
CAMERA_FRAME = "camera_link"
CAN_ON_ITS_SIDE = Box(0.9, 0.0, 0.066, 0.12, 0.066)
UPRIGHT_CAN = Box(0.9, 0.0, 0.066, 0.066, 0.12)
STILL = RobotPose()


@pytest.fixture(scope="module")
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(ros):
    with patch("tf2_ros.TransformListener"):
        depth_node = DepthCloudNode()
    depth_node.pub_points = Mock()
    depth_node.pub_marks = Mock()
    info = CameraInfo()
    info.k = [FOCAL_PX, 0.0, COLUMNS / 2, 0.0, FOCAL_PX, ROWS / 2, 0.0, 0.0, 1.0]
    depth_node.on_camera_info(info)
    yield depth_node
    depth_node.destroy_node()


def stamp(frame: int) -> Time:
    return Time(sec=100 + frame // 10, nanosec=frame % 10 * 100_000_000)


def transform(parent: str, frame: int, robot: RobotPose) -> TransformStamped:
    rotation, position = camera_to_room(robot)
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.header.stamp = stamp(frame)
    msg.child_frame_id = CAMERA_FRAME
    shift, turn = msg.transform.translation, msg.transform.rotation
    shift.x, shift.y, shift.z = map(float, position)
    turn.x, turn.y, turn.z, turn.w = map(
        float, Rotation.from_matrix(rotation).as_quat()
    )
    return msg


def image(frame: int, robot: RobotPose, boxes: list[Box]) -> Image:
    msg = Image(height=ROWS, width=COLUMNS, encoding="16UC1", step=2 * COLUMNS)
    msg.header.frame_id = CAMERA_FRAME
    msg.header.stamp = stamp(frame)
    msg.data = depth_image_mm(robot, boxes).tobytes()
    return msg


def place_camera_on_robot(node) -> None:
    """The fixed mount: what the robot's URDF gives, as the node reads it."""
    rotation, position = camera_to_room(STILL)
    node.floor_directions = rotation.astype(np.float32)
    node.camera_height_m = float(position[2])


def show(node, frame: int, robot: RobotPose, boxes: list[Box]) -> np.ndarray:
    """One image with its pose known; returns the marks in the room, (N, 3)."""
    node.tf_buffer.set_transform(transform("odom", frame, robot), "test")
    node.on_image(image(frame, robot, boxes))
    node.mark_when_posed()
    rotation, position = camera_to_room(robot)
    return cloud_points(node.pub_marks) @ rotation.T + position


def cloud_points(publisher: Mock) -> np.ndarray:
    cloud = publisher.publish.call_args.args[0]
    return np.frombuffer(cloud.data, dtype=np.float32).reshape(-1, 3)


class TestWhatIsMarked:
    @pytest.fixture(autouse=True)
    def camera_on_robot(self, node):
        place_camera_on_robot(node)

    @pytest.mark.parametrize("box", [CAN_ON_ITS_SIDE, UPRIGHT_CAN])
    def test_a_can_is_marked_where_it_is_from_the_fifth_image(self, node, box):
        marks = [show(node, i, STILL, [box]) for i in range(5)]
        assert [len(points) for points in marks[:4]] == [0, 0, 0, 0]
        assert len(marks[4]) > 0
        assert np.abs(marks[4][:, 0] - box.centre_x_m).max() < 0.05
        assert np.abs(marks[4][:, 1]).max() < box.width_m / 2 + 0.01

    def test_an_empty_floor_is_never_marked(self, node):
        assert all(len(show(node, i, STILL, [])) == 0 for i in range(7))

    def test_a_thing_lower_than_the_limit_is_not_marked(self, node):
        low = Box(0.9, 0.0, 0.10, 0.20, 0.03)
        assert all(len(show(node, i, STILL, [low])) == 0 for i in range(7))

    def test_a_steady_thing_too_small_to_matter_is_not_marked(self, node):
        # Under 5 cm2 of it stands above the 4 cm limit.
        twig = Box(0.9, 0.0, 0.012, 0.012, 0.08)
        is_seen = depth_image_mm(STILL, [twig]) != depth_image_mm(STILL, [])
        assert is_seen.any()
        assert all(len(show(node, i, STILL, [twig])) == 0 for i in range(7))

    def test_a_can_is_marked_while_the_robot_turns_and_drives(self, node):
        # 1 rad/s and 0.4 m/s: the can slides 12 pixels an image across the picture.
        poses = [RobotPose(0.04 * i, 0.0, 0.1 * (i - 3)) for i in range(7)]
        marks = [show(node, i, pose, [CAN_ON_ITS_SIDE]) for i, pose in enumerate(poses)]
        for points in marks[4:]:
            assert len(points) > 0
            assert np.abs(points[:, 0] - 0.9).max() < 0.05
            assert np.abs(points[:, 1]).max() < 0.08

    def test_thinned_marks_still_fill_every_costmap_cell(self, node):
        def costmap_cells(points):
            return {tuple(cell) for cell in np.floor(points / 0.05).astype(int)}

        pose = RobotPose(0.03, 0.02, 0.2)
        with patch("dome_nav.depth_cloud_node.MARK_SPACING_M", 0.0001):
            every_mark = [show(node, i, pose, [UPRIGHT_CAN]) for i in range(5)][-1]
        thinned = show(node, 5, pose, [UPRIGHT_CAN])
        assert len(thinned) < len(every_mark)
        assert costmap_cells(thinned) == costmap_cells(every_mark)

    def test_marks_stop_with_the_first_image_without_the_can(self, node):
        for i in range(5):
            show(node, i, STILL, [UPRIGHT_CAN])
        assert len(show(node, 5, STILL, [])) == 0


class TestSendingFewerClouds:
    @pytest.fixture(autouse=True)
    def every_second_result(self, node):
        place_camera_on_robot(node)
        node.publish_every = 2

    def test_only_every_second_result_is_sent(self, node):
        for i in range(6):
            show(node, i, STILL, [])
        assert node.pub_points.publish.call_count == 3
        assert node.pub_marks.publish.call_count == 3

    def test_a_can_is_still_marked_from_the_fifth_image(self, node):
        # All images count towards the five in a row, the unsent ones too.
        for i in range(5):
            show(node, i, STILL, [UPRIGHT_CAN])
        assert node.pub_marks.publish.call_count == 3
        assert len(cloud_points(node.pub_marks)) > 0


class TestImagesAndPoses:
    def test_every_second_reading_goes_out_for_clearing(self, node):
        place_camera_on_robot(node)
        show(node, 0, STILL, [UPRIGHT_CAN])
        depth_mm = depth_image_mm(STILL, [UPRIGHT_CAN]).reshape(ROWS, COLUMNS)[::2, ::2]
        points_m = cloud_points(node.pub_points)
        assert 0 < np.count_nonzero(depth_mm) < depth_mm.size
        assert len(points_m) == np.count_nonzero(depth_mm)

    def test_an_image_waits_for_its_pose(self, node):
        place_camera_on_robot(node)
        node.on_image(image(0, STILL, [UPRIGHT_CAN]))
        node.mark_when_posed()
        node.pub_marks.publish.assert_not_called()
        node.tf_buffer.set_transform(transform("odom", 0, STILL), "test")
        node.mark_when_posed()
        node.pub_marks.publish.assert_called_once()

    def test_a_newer_image_takes_the_place_of_the_waiting_one(self, node):
        place_camera_on_robot(node)
        node.on_image(image(0, STILL, []))
        node.on_image(image(1, STILL, []))
        for frame in (0, 1):
            node.tf_buffer.set_transform(transform("odom", frame, STILL), "test")
        node.mark_when_posed()
        (cloud,) = node.pub_marks.publish.call_args.args
        assert cloud.header.stamp == stamp(1)

    def test_an_image_is_dropped_until_the_camera_is_placed(self, node):
        node.on_image(image(0, STILL, [UPRIGHT_CAN]))
        node.pub_points.publish.assert_not_called()
        assert node.waiting_readings is None

    def test_the_mount_is_read_from_tf(self, node):
        mount = transform("base_footprint", 0, STILL)
        node.tf_buffer.set_transform_static(mount, "test")
        assert node.has_camera_pose(CAMERA_FRAME)
        rotation, position = camera_to_room(STILL)
        assert node.floor_directions == pytest.approx(rotation, abs=1e-5)
        assert node.camera_height_m == pytest.approx(position[2])

    def test_another_image_encoding_is_refused(self, node):
        msg = image(0, STILL, [])
        msg.encoding = "32FC1"
        with pytest.raises(ValueError):
            node.on_image(msg)


def test_the_node_and_the_costmap_use_the_same_limits(node):
    params = yaml.safe_load(CONFIG.read_text())["local_costmap"]["local_costmap"]
    source = params["ros__parameters"]["voxel_layer"]["depth_mark"]
    assert node.band.min_height_m == source["min_obstacle_height"]
    assert node.band.max_height_m == source["max_obstacle_height"]
    assert math.isclose(node.band.max_range_m, source["obstacle_max_range"])
