#!/usr/bin/env python3
# test_launch_units — each launch unit starts exactly its own nodes (F36)
# Author: Pito Salas and Claude Code
# Version: 11
# Created: 2026-11-23
# Updated: 2026-12-14
# Open Source Under MIT license
"""Tests for `dome_nav.launch_units` with a fake BetterLaunch.

The fake records `node` and `process` calls and resolves `find` to a fake
share path, so no launch framework or ROS graph is needed. It has no
`include`: an upstream launch file must not run in better_launch's fork (I31).
DOME_HOME points at a temp dir so saved-map paths are checkable and nothing
touches ~/.dome.
"""

import dataclasses
from pathlib import Path

import pytest
import yaml

from dome_nav.frontier_params import FrontierParams
from dome_nav.launch_units import (
    DEPTH_MARKS_TOPIC,
    DEPTH_POINTS_TOPIC,
    EXPLORER_PARAMS,
    NAV2_EXPLORE_CONFIG,
    UNITS,
    UnitArgs,
    start_unit,
)

ROBOT_UNITS = (
    "slam",
    "slam_localize",
    "nav2",
    "explorer",
    "announcer",
    "depth_cloud",
    "floor_clutter",
)
CONFIG = Path(__file__).parent.parent / "config"
NAV2_PARAMS = "/share/dome_nav/nav2_params_explore_real.yaml"


class FakeBetterLaunch:
    def __init__(self):
        self.processes = []
        self.nodes = []

    def find(self, package, file_name):
        return f"/share/{package}/{file_name}"

    def process(self, command, **kwargs):
        self.processes.append((command, kwargs))

    def node(self, package, executable, **kwargs):
        self.nodes.append((package, executable, kwargs))


class RealConfigLaunch(FakeBetterLaunch):
    """Finds the package's own config files, for units that merge them."""

    def find(self, package, file_name):
        return str(CONFIG / file_name)


@pytest.fixture(autouse=True)
def dome_home(tmp_path, monkeypatch):
    monkeypatch.setenv("DOME_HOME", str(tmp_path))
    return tmp_path


def unit_args(map_name="lab", sim_time=False):
    return UnitArgs(
        map_name=map_name,
        sim_time=sim_time,
        max_explore_radius=4.0,
        blacklist_radius=0.7,
    )


def run(unit, args=None):
    bl = FakeBetterLaunch()
    start_unit(bl, unit, ROBOT_UNITS, args or unit_args())
    return bl


def ros2_launch(bl) -> tuple[str, str, dict[str, str]]:
    """The one `ros2 launch` process: its package, launch file and arguments."""
    ((command, _),) = bl.processes
    assert command[:2] == ["ros2", "launch"]
    package, launch_file, *arguments = command[3:]
    return package, launch_file, dict(item.split(":=") for item in arguments)


class TestStartUpFaults:
    @pytest.mark.parametrize("unit", ["slam", "nav2"])
    def test_nothing_the_unit_starts_uses_shared_memory(self, unit):
        bl = run(unit)
        started = [kwargs for *_, kwargs in (*bl.processes, *bl.nodes)]
        assert len(started) == 2
        for kwargs in started:
            assert kwargs["env"]["FASTDDS_BUILTIN_TRANSPORTS"] == "UDPv4"


class TestSlam:
    def test_launches_slam_toolbox_with_our_config(self):
        assert ros2_launch(run("slam")) == (
            "slam_toolbox",
            "online_async_launch.py",
            {
                "slam_params_file": "/share/dome_nav/mapper_params_online_async.yaml",
                "use_sim_time": "false",
            },
        )

    def test_slam_manager_saves_under_the_map_name(self, dome_home):
        (node,) = run("slam").nodes
        assert node[:2] == ("dome_nav", "slam_manager_node")
        assert node[2]["params"]["map_persist_path"] == str(
            dome_home / "slam_maps" / "lab"
        )

    def test_sim_time_reaches_both(self):
        bl = run("slam", unit_args(sim_time=True))
        assert ros2_launch(bl)[2]["use_sim_time"] == "true"
        assert bl.nodes[0][2]["use_sim_time"] is True


class TestNav2:
    def test_launches_navigation_composed_with_explore_config(self):
        bl = run("nav2")
        assert ros2_launch(bl) == (
            "nav2_bringup",
            "navigation_launch.py",
            {
                "params_file": NAV2_PARAMS,
                "use_sim_time": "false",
                "log_level": "warn",
                "use_composition": "True",
                "container_name": "nav2_container",
            },
        )

    def test_starts_one_container_with_explore_config(self):
        (node,) = run("nav2").nodes
        assert node[:2] == ("rclcpp_components", "component_container_isolated")
        assert node[2]["name"] == "nav2_container"
        assert node[2]["param_files"] == NAV2_PARAMS
        assert node[2]["use_sim_time"] is False
        assert node[2]["log_level"] == "warn"

    def test_container_name_matches_the_launch(self):
        bl = run("nav2")
        assert bl.nodes[0][2]["name"] == ros2_launch(bl)[2]["container_name"]

    def test_nav2_log_level_passes_through(self):
        args = UnitArgs("lab", False, 4.0, 0.7, log_level="debug")
        bl = run("nav2", args)
        assert ros2_launch(bl)[2]["log_level"] == "debug"
        assert bl.nodes[0][2]["log_level"] == "debug"

    def test_sim_time_reaches_both(self):
        bl = run("nav2", unit_args(sim_time=True))
        assert ros2_launch(bl)[2]["use_sim_time"] == "true"
        assert bl.nodes[0][2]["use_sim_time"] is True

    def test_bad_log_level_raises(self):
        with pytest.raises(ValueError):
            UnitArgs("lab", False, 4.0, 0.7, log_level="loud")

    def test_needs_no_map_name(self):
        assert run("nav2", unit_args(map_name="")).processes


class TestGoalsFromAPerson:
    def test_container_and_launch_get_the_same_tighter_params(self):
        bl = RealConfigLaunch()
        args = dataclasses.replace(unit_args(), goals="person")
        start_unit(bl, "nav2", ROBOT_UNITS, args)
        params_file = ros2_launch(bl)[2]["params_file"]
        assert bl.nodes[0][2]["param_files"] == params_file
        controller = yaml.safe_load(Path(params_file).read_text())["controller_server"]
        checker = controller["ros__parameters"]["general_goal_checker"]
        assert checker["yaw_goal_tolerance"] < 0.5

    def test_an_unknown_sender_raises(self):
        with pytest.raises(ValueError):
            dataclasses.replace(unit_args(), goals="cat")


class TestSlamLocalize:
    @pytest.fixture
    def started(self, dome_home):
        maps = dome_home / "slam_maps"
        maps.mkdir()
        for suffix in (".posegraph", ".data"):
            (maps / f"lab{suffix}").touch()
        bl = RealConfigLaunch()
        start_unit(bl, "slam_localize", ROBOT_UNITS, unit_args())
        return bl

    def test_localizes_on_the_named_map(self, started, dome_home):
        package, launch_file, arguments = ros2_launch(started)
        assert (package, launch_file) == ("slam_toolbox", "localization_launch.py")
        params = yaml.safe_load(Path(arguments["slam_params_file"]).read_text())
        slam = params["slam_toolbox"]["ros__parameters"]
        assert slam["map_file_name"] == str(dome_home / "slam_maps" / "lab")

    def test_nothing_runs_that_could_save_over_the_map(self, started):
        assert started.nodes == []

    def test_uses_no_shared_memory(self, started):
        ((_, kwargs),) = started.processes
        assert kwargs["env"]["FASTDDS_BUILTIN_TRANSPORTS"] == "UDPv4"

    def test_a_map_never_saved_raises(self):
        with pytest.raises(FileNotFoundError):
            start_unit(RealConfigLaunch(), "slam_localize", ROBOT_UNITS, unit_args())


class TestExplorer:
    def test_starts_only_the_explorer_node(self):
        bl = run("explorer")
        assert bl.processes == []
        assert [node[:2] for node in bl.nodes] == [
            ("dome_nav", "explorer_manager_node")
        ]

    def test_params_carry_real_settings_and_launch_args(self):
        params = run("explorer").nodes[0][2]["params"]
        assert params == {
            **EXPLORER_PARAMS,
            "max_explore_radius": 4.0,
            "blacklist_radius": 0.7,
            "map_name": "lab",
            "use_sim_time": False,
        }

    def test_every_real_setting_names_a_frontier_parameter(self):
        frontier_fields = {field.name for field in dataclasses.fields(FrontierParams)}
        assert set(EXPLORER_PARAMS) <= frontier_fields

    def test_path_distance_reaches_the_explorer_node(self):
        params = run("explorer").nodes[0][2]["params"]
        assert params["use_path_distance"] is True

    def test_no_goal_is_sent_inside_the_nav2_goal_tolerance(self):
        config = Path(__file__).parent.parent / "config" / NAV2_EXPLORE_CONFIG
        controller = yaml.safe_load(config.read_text())["controller_server"]
        goal_checker = controller["ros__parameters"]["general_goal_checker"]
        assert EXPLORER_PARAMS["min_goal_dist_m"] > goal_checker["xy_goal_tolerance"]


class TestAnnouncer:
    def test_starts_only_the_announcer_without_a_map_name(self):
        bl = run("announcer", unit_args(map_name=""))
        assert bl.processes == []
        assert [node[:2] for node in bl.nodes] == [("dome_nav", "event_announcer_node")]


class TestDepthCloud:
    def test_starts_only_the_cloud_node_without_a_map_name(self):
        bl = run("depth_cloud", unit_args(map_name=""))
        assert bl.processes == []
        assert [node[:2] for node in bl.nodes] == [("dome_nav", "depth_cloud_node")]

    def test_reads_the_small_depth_image_and_its_own_camera_info(self):
        remaps = run("depth_cloud").nodes[0][2]["remaps"]
        assert remaps["image"] == "/oak/depth_small"
        assert remaps["camera_info"] == "/oak/depth_small/camera_info"

    def test_publishes_a_clearing_cloud_and_a_marking_cloud(self):
        remaps = run("depth_cloud").nodes[0][2]["remaps"]
        assert remaps["points"] == "/dome_nav/depth_points"
        assert remaps["marks"] == "/dome_nav/depth_marks"

    def test_sim_time_reaches_the_node(self):
        (node,) = run("depth_cloud", unit_args(sim_time=True)).nodes
        assert node[2]["use_sim_time"] is True


def local_costmap() -> dict:
    config = Path(__file__).parent.parent / "config" / NAV2_EXPLORE_CONFIG
    costmap = yaml.safe_load(config.read_text())["local_costmap"]["local_costmap"]
    return costmap["ros__parameters"]


def local_voxel_layer() -> dict:
    return local_costmap()["voxel_layer"]


class TestDepthCostmapSources:
    def test_marking_reads_the_filtered_cloud_and_clearing_every_reading(self):
        layer = local_voxel_layer()
        sources = layer["observation_sources"].split()
        assert {"scan", "depth_mark", "depth_clear"} <= set(sources)
        assert layer["depth_mark"]["topic"] == DEPTH_MARKS_TOPIC
        assert layer["depth_clear"]["topic"] == DEPTH_POINTS_TOPIC

    def test_marking_excludes_the_floor_and_clearing_includes_it(self):
        layer = local_voxel_layer()
        mark, clear = layer["depth_mark"], layer["depth_clear"]
        assert mark["marking"] is True and mark["clearing"] is False
        assert clear["marking"] is False and clear["clearing"] is True
        assert mark["min_obstacle_height"] > 0.0
        assert clear["min_obstacle_height"] < 0.0

    def test_depth_marks_nothing_beyond_the_rolling_costmap(self):
        half_width_m = local_costmap()["width"] / 2
        assert local_voxel_layer()["depth_mark"]["obstacle_max_range"] <= half_width_m


class TestStartUnit:
    @pytest.mark.parametrize("unit", ["slam", "slam_localize", "explorer"])
    def test_map_units_require_a_map_name(self, unit):
        with pytest.raises(ValueError):
            run(unit, unit_args(map_name=""))

    def test_unknown_unit_raises(self):
        with pytest.raises(ValueError):
            run("teleport")

    def test_unit_not_offered_by_this_file_raises(self):
        bl = FakeBetterLaunch()
        with pytest.raises(ValueError):
            start_unit(bl, "nav2", ("slam", "explorer"), unit_args())

    def test_every_unit_is_offered_on_the_robot(self):
        assert set(UNITS) == set(ROBOT_UNITS)


class TestSim:
    """`sim` picks the Gazebo sim's params; `sim_time` alone does not (dome2 F06)."""

    def test_sim_time_alone_keeps_real_params(self):
        bl = run("nav2", unit_args(sim_time=True))
        assert ros2_launch(bl)[2]["params_file"] == NAV2_PARAMS

    def test_sim_selects_sim_slam_params(self):
        bl = run("slam", dataclasses.replace(unit_args(), sim=True))
        assert ros2_launch(bl)[2]["slam_params_file"] == (
            "/share/dome_nav/mapper_params_online_async_sim.yaml"
        )

    def test_sim_selects_sim_nav2_params(self):
        bl = run("nav2", dataclasses.replace(unit_args(), sim=True))
        assert ros2_launch(bl)[2]["params_file"] == (
            "/share/dome_nav/nav2_params_explore_sim.yaml"
        )

    def test_sim_explorer_tuned_from_file(self):
        (node,) = run("explorer", dataclasses.replace(unit_args(), sim=True)).nodes
        assert node[2]["param_files"] == ["/share/dome_nav/explorer_sim.yaml"]
        assert not EXPLORER_PARAMS.keys() & node[2]["params"].keys()

    def test_explore_params_file_wins(self):
        args = dataclasses.replace(
            unit_args(), sim=True, explore_params="explorer_wide.yaml"
        )
        (node,) = run("explorer", args).nodes
        assert node[2]["param_files"] == ["/share/dome_nav/explorer_wide.yaml"]

    def test_robot_explorer_has_no_params_file(self):
        (node,) = run("explorer").nodes
        assert node[2]["param_files"] == []
        assert EXPLORER_PARAMS.items() <= node[2]["params"].items()


def test_sim_explorer_file_names_known_parameters():
    """Every key in explorer_sim.yaml is one the explorer declares."""
    config = Path(__file__).parent.parent / "config" / "explorer_sim.yaml"
    tuning = yaml.safe_load(config.read_text())["/**"]["ros__parameters"]
    declared = {field.name for field in dataclasses.fields(FrontierParams)}
    assert tuning.keys() <= declared | EXPLORER_PARAMS.keys()


def test_sim_collision_monitor_feeds_twist_mux():
    config = Path(__file__).parent.parent / "config" / "nav2_params_explore_sim.yaml"
    params = yaml.safe_load(config.read_text())
    monitor = params["collision_monitor"]["ros__parameters"]
    assert monitor["cmd_vel_out_topic"] == "cmd_vel_nav2"
