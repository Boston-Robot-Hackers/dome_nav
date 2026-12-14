# TF36 Launch units, for Feature F36

**Date Created:** 2026-11-23

Task file name must be `TFNN-<slug>.md` where `NN` matches the feature number.

Each step is numbered `TFNN.N`, matching this file's own `TFNN` (e.g. `TF03.0`,
`TF03.1`, ...), starting at `.0`.

For each task step, add a test when feasible. If not feasible, note why.

## Status

| Step | Title | Status |
|---|---|---|
| TF36.0 | Shared unit implementations | done (2026-11-23) |
| TF36.1 | `robot.launch.py --unit` | done (2026-11-23) — `--unit` (default `slam`, so the old |
| TF36.2 | New `remote.launch.py` | done (2026-11-23) — units `slam`, `explorer` (default |
| TF36.3 | `localization` unit and `nav` mode | not done — plan rewritten 2026-12-12; needs the robot to check |
| TF36.4 | Test-writing pass | done (2026-11-23) — suite 261 passed; the 4 known live-stack |
| TF36.5 | Verify, then retire the old files | not done — first attempt 2026-11-23 failed |
| TF36.6 | Docs | done (2026-11-23) — spec *Modes* (modes = dome2 option sets of units), *Launch files*, *Testability*; `notes.md` *Launch*; README (also corrected its stale map-persistence paragraph); `tunable_parameters.md`; config and `robot_nav.launch.py` comments; dome2's convention example. |
| TF36.7 | `slam_localize` unit and goals from a person (dome2 TF21.1) | built 2026-12-14; drive on the robot not done |

## TF36.0 — Shared unit implementations

**Result:** `dome_nav/launch_units.py` — `UnitArgs` dataclass, `start_slam`,
`start_nav2`, `start_explorer`, a `UNITS` table and `start_unit(bl, unit,
allowed, unit_args)`, which raises on a unit the file doesn't offer. `slam`
and `explorer` require `map_name`; `nav2` doesn't. Imports no launch
framework. Tests: `test_launch_units.py` (12).

**Description**: One function per unit (`slam`, `nav2`, `explorer`), each
taking a `BetterLaunch` plus the forwarded arguments and starting that unit's
nodes. They live in one module under `dome_nav/`, imported by both launch
files.

- `slam` = what `robot.launch.py --mode slam` starts today.
- `nav2` = `robot_explore.launch.py`'s `navigation_launch.py` include, with
  `nav2_params_explore_real.yaml`.
- `explorer` = `robot_explore.launch.py`'s `explorer_manager_node`, same
  params.

**Test**: a fake `BetterLaunch` recording `include`/`node` calls; each unit
starts exactly its nodes, with the expected config files and params.

## TF36.1 — `robot.launch.py --unit`

`--map_name`-only call still starts SLAM), plus `--max_explore_radius` and
`--blacklist_radius` for the explorer. `--help` parses.

**Description**: Replace `--mode` with `--unit` (`slam`, `nav2`,
`explorer`). Unknown units raise. Keep `--map_name` and `--sim_time` as the
stack names and types. Header usage and docstrings updated.

**Test**: unknown unit raises; each unit calls its implementation (fake
`BetterLaunch`). Manual: `bl dome_nav robot.launch.py --help` parses.

## TF36.2 — New `remote.launch.py`

`explorer`); `nav2` raises. Added to dome2's `launch_inventory.md` as
**keep**. `--help` parses on the Pi; VM not yet checked. Tests for both
files: `test_launch_files.py` (8), with a stub better_launch.

**Description**: Same shape as TF36.1, offering the remote-capable units
(`slam`, `explorer`). Entry function `remote_launch`.

**Test**: as TF36.1. Manual: `--help` parses on the VM.

## TF36.3 — `localization` unit and `nav` mode

**Description** (rewritten 2026-12-12, when I13 closed):

- **One Nav2 config.** `nav` mode uses `nav2_params_explore_real.yaml`, the
  tuned one. If nav mode needs a different value (a tighter goal tolerance,
  for example), it goes in a small override, with the reason.
- **A small localization config** with only `amcl` and `map_server`, cut down
  from `nav2_params_localization_real.yaml` and checked against Kilted's
  upstream file.
- **A `localization` unit** (`map_server` + `amcl`) in both launch files. The
  map follows `--map_name`, not the hard-coded `basement1`, which is not on
  the robot. It needs the map's `.pgm` and `.yaml` (I16).
- **Then delete,** after listing them for approval: `nav2_params_real.yaml`,
  `nav2_params_explore_real_mini.yaml` and `robot_nav.launch.py`.

Unblocks `dome_mission` I02 (no `/amcl_pose`), and so its F04.

**Test**: as TF36.1, plus the map path follows `--map_name`. On the robot:
Nav2 and `amcl` reach `active`, and a goal is driven on a saved map.

## TF36.4 — Test-writing pass

`test_map_validation` tests need a robot. dome2's convention suite also
passes over both files.

**Description**: Make sure every unit and both files are covered, and the
full suite passes with `python3 -m pytest test/` (the 4 live-stack
`test_map_validation` tests excepted).

**Test**: the suite itself.

## TF36.5 — Verify, then retire the old files

**Attempt 1 (2026-11-23, `n2301`):** placement worked (dome2 TF10.6). The
robot made one move, then every goal failed with `START_OCCUPIED` on a
phantom cell under it (I17), and the explorer blacklisted 25 frontiers (I14,
now fixed). Re-run after nudging the robot.

**Description**: Run the F36 demo by hand (explorer on the VM). Once
`explore` through units is demonstrated, delete `robot_explore.launch.py`
and remove it from dome2's `KNOWN_EXCEPTIONS`. `robot_nav.launch.py` goes
only after TF36.3 is demonstrated. List the deletions and get approval
before any `git rm`.

**Test**: manual only — launching moves the robot. dome2's convention test
catches stale references to deleted files.

## TF36.6 — Docs

**Description**: Update the spec's *Modes* section (modes are option sets,
not launch variants), `notes.md` → *Launch*, and the README launch commands.

**Test**: none (documents). dome2's stale-reference test covers launch-file
names.

## TF36.7 — `slam_localize` unit and goals from a person (dome2 TF21.1)

**Description** (approved by the user, 2026-12-14): what `dm nav2` needs from
dome_nav. It does not replace TF36.3, which adds `/amcl_pose`.

- **Unit `slam_localize`:** slam_toolbox's `localization_launch.py` on the saved
  map `--map_name`. No `slam_manager`, so the map can't be saved over.
- **`--goals person`** for the `nav2` unit: 0.25 m and 0.25 rad in place of
  0.5 m and any heading.
- Both are merged copies of the tuned configs (`merged_configs.py`).
- `map_start_at_dock` can't be used: the localization node says it is "not
  supported". It gets the start pose (0, 0, 0) instead.

**Test**: `test_merged_configs.py`, `test_launch_units.py`.

**Checked by replay, 2026-12-14:** slam_toolbox with this unit's params, on its
own ROS domain, fed the scans and odometry of a recorded run.

| Recording, map, start | Result |
|---|---|
| `low7` on `low7`, from the map's (0, 0), where `low7` began | within 3 cm of the live run, 11 cm for a moment while driving |
| `low7` on `low7`, 6 m away, pose given 0.3 m and 15° wrong | right to about 10 cm at once, 1 cm after 80 s of driving |
| `low7` on `low7`, 6 m away, **no pose given** | **stays 6 m wrong** for the whole 70 s |
| `low6` on `low7`, taken to start at the map's origin | poor fit for about 80 s, then good, then 68 % |

**So the pose must always be set or checked in rviz before a goal is sent.** With a
wrong pose nothing warns, and Nav2 drives by the wrong part of the map.

It used about 0.1 of a core at four times real speed. The saved map was
unchanged.

**Left:** on the robot, set the pose, send a goal, and look at where and how it
stops.
