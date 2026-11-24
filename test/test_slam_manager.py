#!/usr/bin/env python3
# test_slam_manager.py — unit tests for SlamManagerNode lifecycle (mock ROS2)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-24
# Updated: 2026-11-24
# Open Source Under MIT license

from unittest.mock import MagicMock, patch

import pytest
import rclpy
from nav_msgs.msg import OccupancyGrid


@pytest.fixture(scope="module")
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(ros):
    from dome_nav.slam_manager_node import SlamManagerNode

    writer = MagicMock(source="slam", path="/fake.jsonl")
    with patch("dome_nav.slam_manager_node.TelemetryWriter", return_value=writer):
        n = SlamManagerNode()
    n.trigger_configure()
    yield n
    n.destroy_node()


# --- lifecycle transitions ---


def test_configure_creates_entities(node):
    assert node.map_sub is not None
    assert node.status_pub is not None
    assert node.serialize_client is not None
    assert node.save_map_client is not None
    assert node.deserialize_client is not None


# --- load (reuse existing map) ---


def test_load_skips_when_no_saved_map(node, tmp_path):
    node.map_persist_path = str(tmp_path / "slam_map")
    node.deserialize_client.call_async = MagicMock()
    node.load_map_if_exists()
    node.deserialize_client.call_async.assert_not_called()


def test_load_calls_service_when_map_exists(node, tmp_path):
    from slam_toolbox.srv import DeserializePoseGraph

    node.map_persist_path = str(tmp_path / "slam_map")
    (tmp_path / "slam_map.posegraph").write_text("")
    node.deserialize_client.wait_for_service = MagicMock(return_value=True)
    node.deserialize_client.call_async = MagicMock(return_value=MagicMock())
    node.load_map_if_exists()
    req = node.deserialize_client.call_async.call_args[0][0]
    assert req.filename == node.map_persist_path
    assert req.match_type == DeserializePoseGraph.Request.START_AT_FIRST_NODE


def test_load_skips_when_service_unavailable(node, tmp_path):
    node.map_persist_path = str(tmp_path / "slam_map")
    (tmp_path / "slam_map.posegraph").write_text("")
    node.deserialize_client.wait_for_service = MagicMock(return_value=False)
    node.deserialize_client.call_async = MagicMock()
    node.load_map_if_exists()
    node.deserialize_client.call_async.assert_not_called()


def test_export_legacy_map_default_true(node):
    assert node.export_legacy_map is True


def test_activate_creates_no_timer(node):
    # F24 removed the periodic-save timer; saves are event-driven only.
    node.trigger_activate()
    assert not hasattr(node, "save_timer")


# --- on_map ---


def test_on_map_sets_map_ready(node):
    assert not node.map_ready
    node.on_map(OccupancyGrid())
    assert node.map_ready


def test_on_map_publishes_mapping_status(node):
    published = []
    node.status_pub.publish = lambda m: published.append(m.data)
    node.on_map(OccupancyGrid())
    assert published == ["mapping"]


# --- save ---


def test_prepare_save_false_when_service_unavailable(node):
    node.serialize_client.wait_for_service = MagicMock(return_value=False)
    assert node.prepare_save() is False


def test_save_map_async_calls_service_with_correct_path(node):
    node.serialize_client.wait_for_service = MagicMock(return_value=True)
    node.serialize_client.call_async = MagicMock(return_value=MagicMock())
    node.save_map_async()
    req = node.serialize_client.call_async.call_args[0][0]
    assert req.filename == node.map_persist_path


def test_save_map_creates_directory(node, tmp_path):
    node.map_persist_path = str(tmp_path / "subdir" / "slam_map")
    node.serialize_client.wait_for_service = MagicMock(return_value=True)
    node.serialize_client.call_async = MagicMock(return_value=MagicMock())
    node.save_map_async()
    assert (tmp_path / "subdir").exists()


def emitted_events(node):
    return [c.args[0]["event"] for c in node.telemetry.write_row.call_args_list]


def test_on_save_done_emits_save_failed_on_future_none(node):
    future = MagicMock()
    future.result.return_value = None
    node.on_save_done(future)
    assert emitted_events(node) == ["map_save_failed"]


def test_on_save_done_emits_map_saved(node):
    node.export_legacy_map = False
    future = MagicMock()
    future.result.return_value = MagicMock()
    node.on_save_done(future)
    assert emitted_events(node) == ["map_saved"]


def test_save_with_service_unavailable_emits_save_failed(node):
    node.serialize_client.wait_for_service = MagicMock(return_value=False)
    node.save_map_async()
    assert emitted_events(node) == ["map_save_failed"]


def test_fresh_map_emits_map_fresh(node, tmp_path):
    node.map_persist_path = str(tmp_path / "nothing_here")
    node.load_map_if_exists()
    assert emitted_events(node) == ["map_fresh"]


def test_load_done_emits_loaded_or_failed(node):
    ok_future, failed_future = MagicMock(), MagicMock()
    failed_future.result.return_value = None
    node.on_load_done(ok_future)
    node.on_load_done(failed_future)
    assert emitted_events(node) == ["map_loaded", "map_load_failed"]


def test_map_name_is_persist_path_basename(node):
    assert node.map_name == node.map_persist_path.rsplit("/", 1)[-1]


def test_on_save_done_triggers_legacy_export(node):
    node.export_legacy_map = True
    future = MagicMock()
    future.result.return_value = MagicMock()
    node.export_legacy_map_async = MagicMock()
    node.on_save_done(future)
    node.export_legacy_map_async.assert_called_once()


def test_on_save_done_skips_legacy_when_disabled(node):
    node.export_legacy_map = False
    future = MagicMock()
    future.result.return_value = MagicMock()
    node.export_legacy_map_async = MagicMock()
    node.on_save_done(future)
    node.export_legacy_map_async.assert_not_called()


def test_on_save_done_skips_legacy_on_posegraph_failure(node):
    node.export_legacy_map = True
    future = MagicMock()
    future.result.return_value = None
    node.export_legacy_map_async = MagicMock()
    node.on_save_done(future)
    node.export_legacy_map_async.assert_not_called()


def test_legacy_save_service_unavailable_logs_warning(node):
    node.save_map_client.wait_for_service = MagicMock(return_value=False)
    with patch.object(node, "get_logger") as mock_logger:
        node.export_legacy_map_async()
        mock_logger().warning.assert_called_once()
    node.save_map_client.call_async = MagicMock()
    node.save_map_client.call_async.assert_not_called()


def test_legacy_save_uses_correct_path(node):

    node.save_map_client.wait_for_service = MagicMock(return_value=True)
    node.save_map_client.call_async = MagicMock(return_value=MagicMock())
    node.export_legacy_map_async()
    req = node.save_map_client.call_async.call_args[0][0]
    assert req.name.data == node.map_persist_path


# --- shutdown persistence: regression for I01 (map must be saved on shutdown) ---


def test_shutdown_saves_when_map_ready(node):
    node.map_ready = True
    node.save_map_sync = MagicMock()
    node.trigger_shutdown()
    node.save_map_sync.assert_called_once()


def test_shutdown_skips_save_when_no_map(node):
    node.map_ready = False
    node.save_map_sync = MagicMock()
    node.trigger_shutdown()
    node.save_map_sync.assert_not_called()
