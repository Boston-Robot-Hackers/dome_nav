# Feature description for feature F40

> **Closed as obsolete 2026-12-05 (user), never started.** F40 renamed
> `--unit` to `--options` to match dome2's `--options`. dome2's F13 replaced
> that with one launch file per activity and no `--options`, so there is
> nothing left to match. `--unit` stays as it is.

> **Renumbered 2026-11-30:** written as F39 on 2026-11-24. A parallel branch
> also used F39 (ROS-free algorithm interface), which kept the number.

# F40 — merge `--unit` into `--options`

**Priority**: Medium

**Date Created:** 2026-11-24

**Done:** no

**Tasks File Created:** yes

**Tests Written:** no

**Test Passing:** no

**Description**: dome_nav's launch files take the same argument as dome2:
`--options`, a space-separated list of unit names. It replaces the
single-valued `--unit`.

### Why

dome2's subsystem names for dome_nav already *are* dome_nav's unit names
(`slam`, `nav2`, `explorer`). The two arguments differ only in how many names
they accept. So there are two words for one concept.

Today, running dome_nav without dome2 also needs one launch per unit.

### Scope

- `robot.launch.py` and `remote.launch.py` take `options: str` (default
  `"slam"`, the same as today's default unit). Each name starts its unit, in
  the order given.
- **Full names only.** There's no prefix matching, because the spec forbids
  dome_nav from depending on another DOME package, and dome2 owns the prefix
  parser.
- **Errors are raised before anything starts:**
  - a name this file doesn't offer
  - a duplicate name
  - an empty list
- `--unit` is removed, with no alias. Only dome2 and the docs use it.
- **dome2:** its per-entry arguments become `{"options": "<unit>"}`. dome2
  still includes dome_nav **once per selected unit**, so placement on the
  robot or the VM works as it does now.
- **Spec:** *Modes* and *Launch files* are updated. "One unit per include
  (`--unit`)" becomes "one or more units per include (`--options`)". dome_nav
  still has no idea of a mode: a mode is still a dome2 option set.
- **Docs:** README, notes.md, tunable_parameters.md and the docstrings move to
  `--options`.

### Out of scope

- Adding `announcer` to dome2's robot `LAUNCH_FILES`. It's missing today, but
  that's separate work.
- Grouping dome2's includes into a single dome_nav include.

## How to Demo

**Setup**: `colcon build --packages-select dome_nav dome2`, then re-source.
Use an isolated `ROS_DOMAIN_ID` on the robot.

**Steps**:

1. On the robot, start two units from a single dome_nav launch:
   `bl dome_nav robot.launch.py --options "slam nav2" --map_name f40demo`
2. `ros2 node list` shows `slam_toolbox`, `slam_manager` and the Nav2 nodes.
3. `bl dome_nav robot.launch.py --options "slam bogus"` fails at once and
   lists the valid units.
4. `bl dome2 robot.launch.py --options "d sl n" --map_name f40demo` starts the
   same nodes as before F40.

**Expected output**: one dome_nav launch starts both units. A bad name fails
before any node starts. dome2's behavior is unchanged.

## Process Gate

After creating this feature file and the corresponding task file, **stop and present the plan to the user**. Do not write any code or content until the user gives explicit approval to proceed.
