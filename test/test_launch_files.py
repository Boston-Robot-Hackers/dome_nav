#!/usr/bin/env python3
# test_launch_files — robot.launch.py and remote.launch.py offer the right units
# Author: Pito Salas and Claude Code
# Version: 2
# Created: 2026-11-23
# Updated: 2026-11-30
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

LAUNCH_DIR = Path(__file__).parent.parent / "launch"

# Every RecordingBetterLaunch created during a test, reset per test.
CREATED: list = []


class RecordingBetterLaunch:
    def __init__(self):
        self.includes = []
        self.nodes = []
        CREATED.append(self)

    def find(self, package, file_name):
        return f"/share/{package}/{file_name}"

    def include(self, package, launch_file, **kwargs):
        self.includes.append((package, launch_file))

    def node(self, package, executable, **kwargs):
        self.nodes.append(executable)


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
    """Call a launch entry function; return what it included and ran."""
    entry(**kwargs)
    (bl,) = CREATED
    return bl.includes, bl.nodes


class TestRobotLaunch:
    def test_default_unit_is_slam(self):
        includes, nodes = started(load("robot.launch.py").robot_launch, map_name="m")
        assert includes == [("slam_toolbox", "online_async_launch.py")]
        assert nodes == ["slam_manager_node"]

    def test_nav2_unit(self):
        includes, nodes = started(load("robot.launch.py").robot_launch, unit="nav2")
        assert includes == [("nav2_bringup", "navigation_launch.py")]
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


class TestSimNavFullLaunch:
    def test_process_title_keeps_ros_log_file_name_short(self, monkeypatch):
        """ROS names its log `<title> (LaunchService)_<pid>_<ms>.log`, max 255."""
        module = load("sim_nav_full.launch.py")
        titles = []
        monkeypatch.setattr(module, "setproctitle", titles.append)
        monkeypatch.setattr(module, "wait_for_map_odom_tf", lambda bl: None)
        module.sim_nav_full_launch(map_name="m" * 200, world_name="multi_room")
        (title,) = titles
        log_file_name = f"{title} (LaunchService)_4194304_1796085510633.log"
        assert len(log_file_name) <= 255
