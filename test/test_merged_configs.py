#!/usr/bin/env python3
# test_merged_configs — merged params keep the tuned values and change only a few
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-14
# Updated: 2026-12-14
# Open Source Under MIT license
"""Run on the package's own config files, since those are what gets merged."""

from pathlib import Path

import pytest
import yaml

from dome_nav.merged_configs import localize_params, person_goal_params

CONFIG = Path(__file__).parent.parent / "config"
NAV2_FILES = ["nav2_params_explore_real.yaml", "nav2_params_explore_sim.yaml"]
SLAM_FILES = ["mapper_params_online_async.yaml", "mapper_params_online_async_sim.yaml"]


@pytest.fixture(autouse=True)
def dome_home(tmp_path, monkeypatch):
    monkeypatch.setenv("DOME_HOME", str(tmp_path))
    return tmp_path


@pytest.fixture
def saved_map(tmp_path) -> str:
    for suffix in (".posegraph", ".data"):
        (tmp_path / f"lab{suffix}").touch()
    return str(tmp_path / "lab")


def flat(config: dict, above: tuple = ()) -> dict:
    """Every value by its path of keys."""
    values = {}
    for key, value in config.items():
        if isinstance(value, dict):
            values |= flat(value, (*above, key))
        else:
            values[*above, key] = value
    return values


def changes(original: Path, merged: str) -> dict:
    """The values that differ, by their last key; no value may be lost."""
    before = flat(yaml.safe_load(original.read_text()))
    after = flat(yaml.safe_load(Path(merged).read_text()))
    assert before.keys() <= after.keys()
    return {path[-1]: v for path, v in after.items() if before.get(path) != v}


@pytest.mark.parametrize("file_name", NAV2_FILES)
def test_a_persons_goal_changes_only_the_two_tolerances(file_name):
    original = CONFIG / file_name
    assert changes(original, person_goal_params(str(original))) == {
        "xy_goal_tolerance": 0.25,
        "yaw_goal_tolerance": 0.25,
    }


@pytest.mark.parametrize("file_name", SLAM_FILES)
def test_localizing_changes_only_how_the_map_is_used(file_name, saved_map):
    original = CONFIG / file_name
    assert changes(original, localize_params(str(original), saved_map)) == {
        "mode": "localization",
        "map_file_name": saved_map,
        "map_start_at_dock": False,
    }


@pytest.mark.parametrize("missing", [".posegraph", ".data"])
def test_half_a_saved_map_is_refused(saved_map, missing):
    Path(saved_map + missing).unlink()
    with pytest.raises(FileNotFoundError):
        localize_params(str(CONFIG / SLAM_FILES[0]), saved_map)


@pytest.mark.parametrize("file_name", NAV2_FILES + SLAM_FILES)
def test_no_number_would_turn_into_text(file_name):
    # YAML reads 1e-10 as text, and ROS then refuses the merged file.
    for path, value in flat(yaml.safe_load((CONFIG / file_name).read_text())).items():
        if isinstance(value, str):
            with pytest.raises(ValueError):
                float(value)
                pytest.fail(f"{path} is text: {value!r}")
