# TF42 Tasks for Feature F42 — Nav2 composed in one process on the robot

**Date Created:** 2026-11-30

Each step is numbered `TF42.N`. For each step, add a test when feasible. If
not feasible, note why.

## Status

| Step | Title | Status |
|---|---|---|
| TF42.0 | Settle the container details | done |
| TF42.1 | Start Nav2 composed in `start_nav2` | done |
| TF42.2 | Tests | done |
| TF42.3 | Spec and notes | done |
| TF42.4 | Live check: Nav2 comes up composed | not done |
| TF42.5 | Measure against the I19 baseline | not done |

Results of runs and measurements: `process/04-tasks/results/TF42-results.md`.

## TF42.0 — Settle the container details

**Description**: Read upstream `bringup_launch.py` and `navigation_launch.py`
(Kilted) and `better_launch`'s `node` and `include`. Record here:

- the container's executable, name, params, remaps and arguments as upstream
  sets them;
- whether `bl.node` can start it as-is, or `bl.compose` is the better fit;
- whether `LoadComposableNodes` waits for the container, so start order does
  not matter.

**Test**: none; this is reading. The findings are recorded in this file.

## TF42.1 — Start Nav2 composed in `start_nav2`

**Description**: In `dome_nav/launch_units.py`:

- start `nav2_container` (`rclcpp_components`,
  `component_container_isolated`) with the explore params file, the `/tf` and
  `/tf_static` remaps and the unit's log level;
- pass `use_composition="True"` (and the container name, if it is not the
  default) to the `navigation_launch.py` include;
- update the module docstring's unit table.

Build with `colcon build --packages-select dome_nav`.

**Test**: covered by TF42.2.

## TF42.2 — Tests

**Description**: Extend `test/test_launch_units.py`:

- the `nav2` unit starts exactly one container node, named `nav2_container`,
  with the explore params file;
- the include carries `use_composition` true;
- the log level reaches both the container and the include;
- sim time reaches both;
- the other units start no container.

Run the whole suite, and ruff on the changed files.

**Test**: `python3 -m pytest test/` passes.

## TF42.3 — Spec and notes

**Description**: State in `spec.md` (*Node placement* / *Launch files*) that
the `nav2` unit runs as one process, and why. Add to `notes.md` how to see
the components (`ros2 component list`) and that Nav2 logs now come from one
process.

**Test**: none; documentation.

## TF42.4 — Live check: Nav2 comes up composed

**Description**: On the robot, F42 *How to Demo* steps 1–3. Record:

- the Nav2 process count (expected: one container);
- the node list, compared with the pre-F42 list in this session;
- the lifecycle state of every Nav2 server (expected: all `active`);
- that a single `NavigateToPose` or `ExploreArea` goal moves the robot.

**Test**: manual, on the robot; the result is recorded here. Not automatable
without the hardware.

## TF42.5 — Measure against the I19 baseline

**Description**: F42 *How to Demo* steps 4–5: one full exploration run with
the 5 s `sar` log. Record here and in I19:

- loopback packets/s (typical and peak), load average peak, CPU idle;
- ACK timeouts and missed-loop-rate warnings in the Nav2 logs;
- the exploration report (goals, reached, aborted, timeouts).

Compare with `f41demo2` (storm) and `f41demo3` (bursts). **Decide: keep, or
revert and move I19 to its next candidate.** One clean run does not prove the
storm is gone, since `f41demo3` had none either; say so in the result.

**Test**: manual, on the robot; the result is recorded here.
