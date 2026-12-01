# TF42 Tasks for Feature F42 — Nav2 composed in one process on the robot

**Date Created:** 2026-11-30

Each step is numbered `TF42.N`. For each step, add a test when feasible. If
not feasible, note why.

## TF42.0 — Settle the container details

**Status**: done

**Description**: Read upstream `bringup_launch.py` and `navigation_launch.py`
(Kilted) and `better_launch`'s `node` and `include`. Record here:

- the container's executable, name, params, remaps and arguments as upstream
  sets them;
- whether `bl.node` can start it as-is, or `bl.compose` is the better fit;
- whether `LoadComposableNodes` waits for the container, so start order does
  not matter.

**Test**: none; this is reading. The findings are recorded in this file.

**Result 2026-11-30:**

- **Upstream container** (`bringup_launch.py`): `rclcpp_components`
  `component_container_isolated`, name `nav2_container`, given the params
  file, `autostart`, the log level and the `/tf` remaps.
- **`bl.node` starts it as-is.** `param_files` passes the file through
  unchanged and `log_level` accepts the ROS name (`"warn"`). `bl.compose`
  is not needed: upstream's `LoadComposableNodes` does the loading.
- **Remaps left out:** `/tf` → `tf` only matters under a namespace, and
  dome_nav uses none. The components still get upstream's own remaps
  (including `cmd_vel` → `cmd_vel_nav`).
- **`autostart` left out of the container:** the lifecycle manager component
  gets it from `navigation_launch.py`, whose default is true.
- **Start order:** the container is started first; the components loaded
  into it on the first try.

## TF42.1 — Start Nav2 composed in `start_nav2`

**Status**: done

**Description**: In `dome_nav/launch_units.py`:

- start `nav2_container` (`rclcpp_components`,
  `component_container_isolated`) with the explore params file, the `/tf` and
  `/tf_static` remaps and the unit's log level;
- pass `use_composition="True"` (and the container name, if it is not the
  default) to the `navigation_launch.py` include;
- update the module docstring's unit table.

Build with `colcon build --packages-select dome_nav`.

**Test**: covered by TF42.2.

**Result 2026-11-30:** done as described; the container name is passed
explicitly as `NAV2_CONTAINER`. Built.

## TF42.2 — Tests

**Status**: done

**Description**: Extend `test/test_launch_units.py`:

- the `nav2` unit starts exactly one container node, named `nav2_container`,
  with the explore params file;
- the include carries `use_composition` true;
- the log level reaches both the container and the include;
- sim time reaches both;
- the other units start no container.

Run the whole suite, and ruff on the changed files.

**Test**: `python3 -m pytest test/` passes.

**Result 2026-11-30:** `TestNav2` in `test_launch_units.py` rewritten (one
container, composed include, log level and sim time reach both, names match);
`test_launch_files.py::test_nav2_unit` updated. **374 passed.** The 4 failures
are `test_map_validation.py`, marked manual, which needs the live stack. Ruff
clean on the three changed files.

## TF42.3 — Spec and notes

**Status**: done

**Description**: State in `spec.md` (*Node placement* / *Launch files*) that
the `nav2` unit runs as one process, and why. Add to `notes.md` how to see
the components (`ros2 component list`) and that Nav2 logs now come from one
process.

**Test**: none; documentation.

**Result 2026-11-30:** added to `spec.md` *What the placement rule asks of
dome_nav* and to `notes.md` *Launch*.

## TF42.4 — Live check: Nav2 comes up composed

**Status**: not done

**Description**: On the robot, F42 *How to Demo* steps 1–3. Record:

- the Nav2 process count (expected: one container);
- the node list, compared with the pre-F42 list in this session;
- the lifecycle state of every Nav2 server (expected: all `active`);
- that a single `NavigateToPose` or `ExploreArea` goal moves the robot.

**Test**: manual, on the robot; the result is recorded here. Not automatable
without the hardware.

**Partial result 2026-11-30 (Nav2 unit alone, no drivers, 60 s):**

- **One process:** a single `component_container_isolated` (46 threads); no
  separate Nav2 server processes.
- **`ros2 component list`** shows all 11 components in `/nav2_container`.
- **Node names match the pre-F42 list**, plus `/nav2_container`.
- **Lifecycle not checked:** with no drivers there is no TF, so the servers
  stayed `inactive` / `unconfigured`, as expected. Needs the full stack.
- **Seen on the way:** the launch file needs a terminal. Run without one it
  prints *"Input is not a terminal"*, aborts the upstream include and leaves
  only the empty container. `--help` on the launch file also crashes
  (`'Docstring' object has no attribute 'expandtabs'`). Neither is F42's.

## TF42.5 — Measure against the I19 baseline

**Status**: not done

**Description**: F42 *How to Demo* steps 4–5: one full exploration run with
the 5 s `sar` log. Record here and in I19:

- loopback packets/s (typical and peak), load average peak, CPU idle;
- ACK timeouts and missed-loop-rate warnings in the Nav2 logs;
- the exploration report (goals, reached, aborted, timeouts).

Compare with `f41demo2` (storm) and `f41demo3` (bursts). **Decide: keep, or
revert and move I19 to its next candidate.** One clean run does not prove the
storm is gone, since `f41demo3` had none either; say so in the result.

**Test**: manual, on the robot; the result is recorded here.
