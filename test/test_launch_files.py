#!/usr/bin/env python3
# test_launch_files — robot.launch.py and remote.launch.py offer the right units
# Author: Pito Salas and Claude Code
# Version: 5
# Created: 2026-11-23
# Updated: 2026-12-15
# Open Source Under MIT license
"""Tests for dome_nav's two launch files (F36).

Each file is loaded with a stub `better_launch` (identity `launch_this`, a
recording `BetterLaunch`), then its entry function is called directly, so the
real unit code runs without a launch framework or ROS graph. Static rules
(header, literal defaults, docstrings) are dome2's
`test_launch_conventions.py`'s job, not repeated here.
"""

import importlib.util
import sys
import types
from pathlib import Path

import pytest

from dome_nav.launch_units import EXPLORER_PARAMS

LAUNCH_DIR = Path(__file__).parent.parent / "launch"

# Every RecordingBetterLaunch created during a test, reset per test.
CREATED: list = []


class RecordingBetterLaunch:
    def __init__(self):
        self.ros2_launches = []
        self.nodes = []
        self.node_params = {}
        CREATED.append(self)

    def find(self, package, file_name):
        return f"/share/{package}/{file_name}"

    def process(self, command, **kwargs):
        self.ros2_launches.append(tuple(command[3:5]))

    def node(self, package, executable, **kwargs):
        self.nodes.append(executable)
        self.node_params[executable] = kwargs.get("params")

    def include(self, package, launch_file, **launch_args):
        pass


@pytest.fixture(autouse=True)
def stub_better_launch(tmp_path, monkeypatch):
    stub = types.ModuleType("better_launch")
    stub.BetterLaunch = RecordingBetterLaunch
    stub.launch_this = lambda **_: lambda func: func
    monkeypatch.setitem(sys.modules, "better_launch", stub)
    monkeypatch.setenv("DOME_HOME", str(tmp_path))
    CREATED.clear()


def load(file_name):
    spec = importlib.util.spec_from_file_location(
        file_name.replace(".", "_"), LAUNCH_DIR / file_name
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def started(entry, **kwargs):
    """Call a launch entry function; return its `ros2 launch` files and nodes."""
    entry(**kwargs)
    (bl,) = CREATED
    return bl.ros2_launches, bl.nodes


def test_robot_explore_uses_the_explorer_units_settings(monkeypatch):
    packages = types.ModuleType("ament_index_python.packages")
    packages.get_package_share_directory = lambda name: f"/share/{name}"
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", packages)
    load("robot_explore.launch.py").robot_explore_launch(map_name="m")
    (bl,) = CREATED
    explorer_params = bl.node_params["explorer_manager_node"]
    assert explorer_params.items() >= EXPLORER_PARAMS.items()


class TestRobotLaunch:
    def test_default_unit_is_slam(self):
        launches, nodes = started(load("robot.launch.py").robot_launch, map_name="m")
        assert launches == [("slam_toolbox", "online_async_launch.py")]
        assert nodes == ["slam_manager_node"]

    def test_nav2_unit(self):
        launches, nodes = started(load("robot.launch.py").robot_launch, unit="nav2")
        assert launches == [("nav2_bringup", "navigation_launch.py")]
        assert nodes == ["component_container_isolated"]

    def test_explorer_unit(self):
        entry = load("robot.launch.py").robot_launch
        assert started(entry, unit="explorer", map_name="m") == (
            [],
            ["explorer_manager_node"],
        )

    def test_unknown_unit_raises(self):
        with pytest.raises(ValueError):
            load("robot.launch.py").robot_launch(unit="localization", map_name="m")


class TestRemoteLaunch:
    def test_default_unit_is_explorer(self):
        entry = load("remote.launch.py").remote_launch
        assert started(entry, map_name="m") == ([], ["explorer_manager_node"])

    def test_slam_unit(self):
        entry = load("remote.launch.py").remote_launch
        assert started(entry, unit="slam", map_name="m") == (
            [("slam_toolbox", "online_async_launch.py")],
            ["slam_manager_node"],
        )

    def test_nav2_is_not_offered_remotely(self):
        with pytest.raises(ValueError):
            load("remote.launch.py").remote_launch(unit="nav2")


def test_remote_units_are_a_subset_of_robot_units():
    # Nothing in dome_nav is remote-only today.
    assert set(load("remote.launch.py").REMOTE_UNITS) <= set(
        load("robot.launch.py").ROBOT_UNITS
    )
