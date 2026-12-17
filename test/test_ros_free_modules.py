#!/usr/bin/env python3
# test_ros_free_modules.py — pure modules must import with no ROS installed (F39)
# Author: Pito Salas and Claude Code
# Version: 6
# Created: 2026-11-26
# Updated: 2026-12-17
# Open Source Under MIT license

import subprocess
import sys
from pathlib import Path

import dome_common
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
COMMON_ROOT = Path(dome_common.__file__).resolve().parent.parent

PURE_MODULES = [
    "dome_nav.explore_context",
    "dome_nav.frontier_explorer",
    "dome_nav.path_distance",
    "dome_nav.frontier_params",
    "dome_nav.frontier_algorithm",
    "dome_nav.hello_world_algorithm",
    "dome_nav.explore_diagnostics",
    "dome_nav.decision_record",
    "dome_nav.explore_report",
    "dome_nav.decision_replay",
    "dome_nav.map_files",
]

# Runs in a fresh interpreter: any import of a ROS package raises ImportError,
# whether or not ROS is installed on the machine running the tests.
BLOCKER = """
import importlib.abc, sys

ROS_ROOTS = {"rclpy", "builtin_interfaces", "rcl_interfaces", "tf2_ros"}

class Blocker(importlib.abc.MetaPathFinder):
    def find_spec(self, name, path, target=None):
        root = name.split(".")[0]
        if root in ROS_ROOTS or root.endswith("_msgs"):
            raise ImportError(f"ROS import blocked: {name}")
        return None

sys.meta_path.insert(0, Blocker())
import importlib
sys.path[:0] = sys.argv[2:]
importlib.import_module(sys.argv[1])
"""


@pytest.mark.parametrize("module", PURE_MODULES)
def test_module_imports_without_ros(module):
    result = subprocess.run(
        [sys.executable, "-I", "-c", BLOCKER, module, str(REPO_ROOT), str(COMMON_ROOT)],
        capture_output=True,
        check=False,
        text=True,
    )
    assert result.returncode == 0, result.stderr
