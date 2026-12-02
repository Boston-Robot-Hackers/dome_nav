# TF42 results

Run results and measurements for `TF42-nav2-composed-on-robot.md`, by step.

## TF42.0 — Settle the container details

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

**Result 2026-11-30:** done as described; the container name is passed
explicitly as `NAV2_CONTAINER`. Built.

## TF42.2 — Tests

**Result 2026-11-30:** `TestNav2` in `test_launch_units.py` rewritten (one
container, composed include, log level and sim time reach both, names match);
`test_launch_files.py::test_nav2_unit` updated. **374 passed.** The 4 failures
are `test_map_validation.py`, marked manual, which needs the live stack. Ruff
clean on the three changed files.

## TF42.3 — Spec and notes

**Result 2026-11-30:** added to `spec.md` *What the placement rule asks of
dome_nav* and to `notes.md` *Launch*.

## TF42.4 — Live check: Nav2 comes up composed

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

**Full stack, first try 2026-12-01 (`f41full1`): failed.** Nav2 bringup
aborted, and the explorer waited on a `NavigateToPose` server that never came
up. The robot did not move.

- **Log:** `behavior_server` failed to configure with *"create_publisher()
  called for existing topic name rt/cmd_vel_nav with incompatible type
  TwistStamped"*; `lifecycle_manager_navigation` then aborted bringup.
- **States:** controller, smoother, planner and route servers `inactive`;
  the other five `unconfigured`.
- **Cause:** `behavior_server` was on the Kilted default (`TwistStamped`)
  while `controller_server` publishes `Twist` on the same topic. Separate
  processes tolerated that; one process does not.
- **Fix:** `enable_stamped_cmd_vel: false` on `behavior_server` and
  `docking_server`, real and sim files; `test_nav2_params.py`.
  `docking_server` was added on the expectation of the same error, not seen.
- **The partial result above missed it:** it counted components and did not
  check lifecycle states.
- **Unverified:** before F42, `behavior_server`'s spin and back-up output was
  `TwistStamped` on a topic read as `Twist`, so recoveries may have done
  nothing.

**Full stack, second try 2026-12-01 (`f41full2`), after the fix: pass.**

- One `component_container_isolated` process; no separate Nav2 servers.
- All ten servers `active`, `docking_server` included.
- An `ExploreArea` goal moved the robot: 15 goals, 9 reached.
- The node list was not compared with a pre-F42 list.

## TF42.5 — Measure against the I19 baseline

**Result 2026-12-01 (robot, `f41full2`, 408 s of exploration, 5 s `sar`):**

- **Loopback:** median 362 packets/s. Nine samples above 9,000, peak 24,549,
  all between 11:51:07 and 11:51:57: stack startup and the first seconds of
  exploration. **None above 5,000 in the seven minutes after.**
- **wlan0:** median 335 packets/s, peak 2,687.
- **Load average:** not logged by `sar -n DEV`. Read by hand: about 10 at
  11:52 (see below), 3.8 at 12:00 just after the run.
- **Nav2 log:** 6 *missed its desired rate* warnings, all in the first
  minute; no ACK timeouts; no *"Costmap timed out"*; 2 transform
  extrapolation errors and 2 collision-monitor stops.
- **Report:** 15 goals, 9 reached, 5 aborted, 1 timeout.
- **Contaminated first minute:** ten `ros2 lifecycle get` calls were run in
  a row at 11:51:54 to check the servers. The load of about 10, the two
  transform errors and one collision-monitor stop fall at that second.
- **Against the baseline:** `f41demo3` had bursts of 10,000–21,500 during the
  run; this run had them only at startup. **One clean run does not prove the
  storm is gone;** `f41demo3` had no storm either.
- **Keep or revert:** not decided.

**Second result 2026-12-02 (robot, `f41full3-3`, 360 s of exploration, 5 s
`sar` with load average, `~/.dome/sar/sar-2026-12-02-f41full3.log`):**

- **The log starts at the goal (07:05:20), not at launch,** so stack startup
  is not in it.
- **Loopback:** median 302 packets/s. Three samples above 9,000: 31,465 at
  07:05:20 (the goal being sent), **19,296 at 07:07:00 and 24,052 at
  07:09:20, both mid-run.** `f41full2` had none after its first minute.
- **wlan0:** median 643 packets/s, peak 10,795 at 07:07:00.
- **Load average (1 min):** median 3.0, peak 6.88 at 07:05:55.
- **Nav2 log:** 5 *missed its desired rate* warnings, **1 ACK timeout**
  (`compute_path_to_pose`, 07:06:59) with the planner at 1.85 Hz one second
  later, 2 *"Failed to get result for follow_path in node halt"* at the
  moments goals 4 and 9 were abandoned. No *"Costmap timed out"*, no
  transform errors.
- **The 07:07:00 burst and the ACK timeout coincide.** The 07:09:20 burst
  falls 3 s after two missed-rate warnings.
- **Report:** 11 goals, 7 reached, 4 stuck.
- **No `ros2` CLI calls were made during the run,** so unlike `f41full2`
  nothing here is contaminated.
- **Reading:** bursts are not confined to startup with F42. Peaks are in the
  `f41demo3` range (21,500), load is lower (6.9 against 13.9). Keep or
  revert is still not decided.

