# TF39 Tasks for Feature F39 — ROS-free exploration algorithm interface

**Date Created:** 2026-11-26

Task file name must be `TFNN-<slug>.md` where `NN` matches the feature number.

Each step is numbered `TFNN.N`, starting at `.0`. Tests that need ROS run on
the VM or dome2 (`/usr/bin/python3 -m pytest`); this Mac has no ROS, which is
the point of the feature.

## Status

| Step | Title | Status |
|---|---|---|
| TF39.0 | Guard test, written first | done |
| TF39.1 | Split the ROS param machinery | done |
| TF39.2 | Plain-data viz hook and RenderContext without ROS Time | done |
| TF39.3 | Split `explore_diagnostics.py` | done |
| TF39.4 | `frontier_count` in the protocol and the frontier algorithm | done |
| TF39.5 | Update the node, tools and spec | done (code 2026-11-26; node tests run on the robot, dome-R1, 2026-11-30 and pass) |
| TF39.6 | Write the remaining tests | done 2026-11-30. Written 2026-11-26; ROS-side tests run on the robot (dome-R1) 2026-11-30: `/usr/bin/python3 -m pytest test/` gave 374 passed, 4 failed. All 4 failures are in `test_map_validation.py`, which is marked `manual` and needs a live stack (`/map`, `map→odom` TF); none was up. No collection errors. |
| TF39.7 | Verify on the VM and in sim | done 2026-11-30 |

## TF39.0 — Guard test, written first

**Description**: Add `test/test_ros_free_modules.py`. For each pure module
(`explore_context`, `frontier_explorer`, `frontier_params`, `frontier_algorithm`,
`hello_world_algorithm`, `explore_diagnostics`) import it in a subprocess whose
`sys.modules` blocks `rclpy` and every `*_msgs` / `builtin_interfaces` /
`rcl_interfaces` package. It fails today for all six; it is the acceptance test
for TF39.1–.4.

**Test**: this is the test.

## TF39.1 — Split the ROS param machinery

**Description**: Create `ros_params.py` holding `ros_descriptor_for` and
`declare_dataclass_params`. `tuning_field` stays in `explore_context.py`.
Replace the protocol's `declare_params(node)` with a `tuning_cls` attribute and
`apply_params(params)`; the node declares and applies. Update `frontier_params`
(drop `declare_frontier_params`), `FrontierAlgorithm`, `HelloWorldAlgorithm`.

**Test**: existing `test_frontier_params.py` / `test_algorithm_registry.py`
round-trip tests updated to the new entry points; `declare_dataclass_params`
tests move to a ROS-side test file.

## TF39.2 — Plain-data viz hook and RenderContext without ROS Time

**Description**: Remove `RenderContext.now`. Replace `render_markers(rc) ->
MarkerArray` with a pure hook returning a small dataclass of world points
(frontier cells, blacklist, goal, exploring flag). Keep `explore_markers.py` as
the node-side adapter that builds the `MarkerArray` and stamps it. Remove the
`visualization_msgs` import from `frontier_algorithm.py`.

**Test**: the algorithm hook test asserts the returned points on a small grid
(no ROS); a node-side test asserts the adapter's marker counts and namespaces
for the same input.

## TF39.3 — Split `explore_diagnostics.py`

**Description**: Keep the plain-data formatters (`cluster_centroid`,
`format_frontier_exhaustion`, its helpers, `format_cluster_summary`) in
`explore_diagnostics.py`. Move `costmap_cell_cost`, `costmap_radius_costs`,
`format_failure_diagnostics`, `failure_costmap_lines` and the lethal-cost
constants that need `OccupancyGrid` to `costmap_diagnostics.py`. Fix imports in
the node and `tools/algo_demo.py`.

**Test**: `test_explore_diagnostics.py` splits along the same line; the pure half
runs without ROS.

## TF39.4 — `frontier_count` in the protocol and the frontier algorithm

**Description**: Add `frontier_count(rc) -> int` to the protocol docstring and to
`FrontierAlgorithm` (count of clusters passing the size filter, from
`latest_clusters`). The node's feedback already calls it.

**Test**: unit test on a fixed grid for the count; node test that feedback
`frontiers_remaining` is non-zero for an algorithm with clusters and 0 for
`HelloWorldAlgorithm`.

## TF39.5 — Update the node, tools and spec

**Description**: Wire the node to the new declaration path and marker adapter;
update `tools/algo_demo.py` imports; correct the spec's *Testability* section so
it lists exactly the modules the guard test covers.

**Test**: `test_explorer_manager_node.py` updated and passing on the VM.

## TF39.6 — Write the remaining tests

Guard check done 2026-11-30: with `import rclpy`, then
`from nav_msgs.msg import OccupancyGrid`, appended to `frontier_algorithm.py`,
`test_ros_free_modules.py` gave 2 failed, 7 passed both times
(`frontier_algorithm`, and `decision_replay`, which imports it). File restored
(checksum matched); 9 passed.

**Description**: Dedicated test-writing task: review coverage across TF39.0–.5,
add edge cases (empty clusters, unknown algorithm name still falls back, an
algorithm with no optional hooks runs a full tick, a `tuning_cls`-less
algorithm declares nothing), and confirm the guard test fails when a ROS import
is deliberately added.

**Test**: the suite itself.

## TF39.7 — Verify on the VM and in sim

**Description**: Full `python3 -m pytest test/` on the VM; one sim exploration
run checking RViz markers and `frontiers_remaining`. Then ruff on changed files
and close the feature.

**Test**: manual live run; record the command and observed result here.

**Result 2026-11-30 (VM, sim, `multi_room`):**

- **Full pytest:** run on the robot, not the VM: 375 passed; the 4 `manual`
  tests in `test_map_validation.py` need a live stack. Ruff clean on the
  changed files at the checkpoint (`fedf364`).
- **Commands:**
  `bl dome_nav sim_nav_full.launch.py --map_name f39sim2 --world_name multi_room`,
  then `ros2 action send_goal --feedback /explore_area
  dome_nav_msgs/action/ExploreArea "{map_name: ''}"` filtered through
  `grep --line-buffered frontiers_remaining | uniq -c`.
- **`frontiers_remaining`:** 0 for the first 2 feedback messages, then 1 for
  12, then 5 for 16. Non-zero while exploring: **pass.**
- **Earlier run (`f39sim`):** 8 goals, ended `NO_TARGETS_BLOCKED` at
  101.57 m², with `frontiers_remaining` 0 after the last goal. "Blocked" with
  a count of 0 is not explained; the count uses the size filter only
  (`usable_clusters`). To be filed.
- **RViz markers:** shown in RViz during the run (user-confirmed), frontier
  and goal markers in the expected colours. RViz ran with software rendering
  on the VM; its Map display logged a GLSL shader link error.
