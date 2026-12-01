# Feature description for feature F39

Feature file name must be `FNN-<slug>.md` where `NN` matches the feature number.

# F39 — ROS-free exploration algorithm interface

**Priority**: Medium

**Date Created:** 2026-11-26

**Done:** yes

**Tasks File Created:** yes

**Tests Written:** yes

**Test Passing:** yes

**Description**: Make the exploration algorithm and its contract importable and
testable without `rclpy` or any ROS message package, as the spec already claims
(*Testability*: `frontier_explorer`, `frontier_params`, `frontier_algorithm`,
`explore_context`, `explore_diagnostics` are "pure, tested without rclpy").
Today that is false: `import dome_nav.frontier_explorer` fails without ROS
because `explore_context.py` imports `builtin_interfaces` and `rcl_interfaces`.

**Why**: a replaceable algorithm should be a pure function of plain data. The
decision seam (`next_goal(ctx) -> GoalDecision`) is already clean; the leaks are
around it.

## Scope

- **Split the param machinery.** `tuning_field` (plain dataclass metadata) stays
  in the contract. `ros_descriptor_for` and `declare_dataclass_params` move to a
  new ROS-side module `ros_params.py`. The node, not the algorithm, declares
  params: the protocol's `declare_params(node)` hook is replaced by a plain
  `tuning_cls` attribute plus `apply_params(params)`.
- **Drop ROS from the context types.** `RenderContext.now` (a ROS `Time`) is
  removed; the node stamps messages itself.
- **Hooks return plain data.** `render_markers` becomes a pure hook returning a
  small dataclass of world points (frontier cells, blacklist, goal). Building
  the `MarkerArray` moves to a node-side adapter (`explore_markers.py`).
- **Split `explore_diagnostics.py`.** Text formatters that read only plain data
  stay; the `OccupancyGrid` costmap helpers (`costmap_cell_cost`,
  `costmap_radius_costs`, `format_failure_diagnostics`) move to a ROS-side
  `costmap_diagnostics.py`.
- **`frontier_count` joins the protocol** and `FrontierAlgorithm` implements it,
  which fixes `ExploreArea` feedback `frontiers_remaining` always being 0.
- **A guard test** imports every pure module with ROS blocked, so a stray ROS
  import fails the plain test run.

## Out of scope

- Returning a ranked candidate list from `next_goal` (would avoid up to 8 full
  detections per tick). Follow-up; relates to F30 and F32.
- Giving the algorithm costmap access or path distance (F30).
- Any change to how the frontier algorithm scores or selects goals.

## Open decisions (recommendation first)

1. **Param declaration.** Recommended: node declares from a `tuning_cls`
   attribute and hands the values back via `apply_params`. Alternative: keep
   `declare_params(node)` and accept that the algorithm module touches `node`
   duck-typed, with no ROS import.
2. **Marker data.** Recommended: a plain `MarkerSpec`-style dataclass. Alternative:
   have the node build markers from `latest_clusters` directly, which leaks
   algorithm state into the node.

## How to Demo

**Setup**: a machine with no ROS installed (this Mac).

**Steps**:
1. `python3 -c "import dome_nav.frontier_algorithm, dome_nav.frontier_params, dome_nav.explore_context"`
2. `python3 -m pytest test/test_frontier_explorer.py test/test_frontier_algorithm.py test/test_frontier_params.py test/test_hello_world_algorithm.py test/test_explore_diagnostics.py -q`
3. On the VM or sim, run an exploration and watch `ExploreArea` feedback.

**Expected output**: steps 1 and 2 succeed without ROS. On the VM the full suite
passes, RViz shows the same frontier, blacklist and goal markers as before, and
`frontiers_remaining` is non-zero while frontiers exist.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
