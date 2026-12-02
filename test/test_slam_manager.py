#!/usr/bin/env python3
# test_slam_manager.py — unit tests for SlamManagerNode lifecycle (mock ROS2)
# Author: Pito Salas and Claude Code
# Version: 3
# Created: 2026-11-24
# Updated: 2026-12-02
# Open Source Under MIT license

import os
import signal
from unittest.mock import MagicMock, patch

import pytest
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger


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


# --- I18: the shutdown save must run while the context is still alive ---


def test_main_saves_before_the_context_shuts_down():
    from dome_nav import slam_manager_node as module

    order = []
    fake_node = MagicMock()
    fake_node.trigger_shutdown.side_effect = lambda: order.append("node_shutdown")

    def stop_from_outside(node, timeout_sec):
        os.kill(os.getpid(), signal.SIGTERM)

    handlers = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        with (
            patch.object(module, "SlamManagerNode", return_value=fake_node),
            patch.object(module.rclpy, "init") as init,
            patch.object(module.rclpy, "spin_once", side_effect=stop_from_outside),
            patch.object(
                module.rclpy,
                "shutdown",
                side_effect=lambda: order.append("context_shutdown"),
            ),
        ):
            module.main()
    finally:
        for signum, handler in handlers.items():
            signal.signal(signum, handler)
    # rclpy's own handlers would shut the context down before on_shutdown saves
    assert init.call_args.kwargs["signal_handler_options"] is SignalHandlerOptions.NO
    assert order == ["node_shutdown", "context_shutdown"]
    fake_node.destroy_node.assert_called_once()


# --- save on request: the explorer asks for a save when a session ends ---


def test_configure_creates_save_service(node):
    assert node.save_service is not None


def test_save_request_refused_before_first_map(node):
    node.map_ready = False
    node.save_map_async = MagicMock()
    response = node.on_save_request(Trigger.Request(), Trigger.Response())
    assert response.success is False
    assert response.message == "no map yet"
    node.save_map_async.assert_not_called()


def test_save_request_starts_a_save(node):
    node.map_ready = True
    node.serialize_client.wait_for_service = MagicMock(return_value=True)
    node.serialize_client.call_async = MagicMock()
    response = node.on_save_request(Trigger.Request(), Trigger.Response())
    assert response.success is True
    node.serialize_client.call_async.assert_called_once()


def test_save_request_reports_missing_serialize_service(node):
    node.map_ready = True
    node.serialize_client.wait_for_service = MagicMock(return_value=False)
    response = node.on_save_request(Trigger.Request(), Trigger.Response())
    assert response.success is False
    assert response.message == "serialize_map unavailable"


# --- I30: the shutdown save must not outlast the launcher's patience ---


def test_shutdown_save_gives_up_at_once_when_slam_toolbox_is_gone(node):
    node.serialize_client.service_is_ready = MagicMock(return_value=False)
    node.serialize_client.wait_for_service = MagicMock()
    node.serialize_client.call_async = MagicMock()
    node.emit_save_failed = MagicMock()
    node.save_map_sync()
    node.serialize_client.wait_for_service.assert_not_called()
    node.serialize_client.call_async.assert_not_called()
    assert "already stopped" in node.emit_save_failed.call_args.args[0]


def test_shutdown_save_waits_less_than_the_launcher_does(node):
    from dome_nav import slam_manager_node as module

    node.serialize_client.service_is_ready = MagicMock(return_value=True)
    node.serialize_client.call_async = MagicMock()
    node.on_save_done = MagicMock()
    with patch.object(module.rclpy, "spin_until_future_complete") as spin:
        node.save_map_sync()
    assert spin.call_args.kwargs["timeout_sec"] <= 2.0
    node.on_save_done.assert_called_once()

