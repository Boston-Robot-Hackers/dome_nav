# TF40 Description for Feature F40

> **Closed as obsolete 2026-12-05 (user), never started.** F40 renamed
> `--unit` to `--options` to match dome2's `--options`. dome2's F13 replaced
> that with one launch file per activity and no `--options`, so there is
> nothing left to match. `--unit` stays as it is.

> **Renumbered 2026-11-30:** written as F39 on 2026-11-24. A parallel branch
> also used F39 (ROS-free algorithm interface), which kept the number.

**Date Created:** 2026-11-24

Task file name must be `TFNN-<slug>.md` where `NN` matches the feature number.

Each step is numbered `TFNN.N`, matching this file's own `TFNN` (e.g. `TF03.0`,
`TF03.1`, ...), starting at `.0`.

For each task step, add a test when feasible. If not feasible, note why.

## Status

| Step | Title | Status |
|---|---|---|
| TF40.0 | Spec update | not done |
| TF40.1 | `parse_options` in `launch_units.py` | not done |
| TF40.2 | Launch files take `--options` | not done |
| TF40.3 | dome2 per-entry arguments | not done |
| TF40.4 | Docs | not done |
| TF40.5 | Test-writing pass | not done |
| TF40.6 | Live verify | not done |

## TF40.0 — Spec update

**Description**: In `process/02-doc/spec.md`, *Modes* and *Launch files*
(including "One file, several units" and open decision 3) move from
`--unit` / "one unit per include" to `--options`, a list of full unit names.

A mode is still a dome2 option set, and dome_nav still has no idea of a mode.

**Test**: none (a doc change). Reviewed in the plan.

## TF40.1 — `parse_options` in `launch_units.py`

**Description**: Add a pure function,
`parse_options(options: str, allowed: tuple[str, ...]) -> list[str]`. It
splits on whitespace and returns the names in the order given.

It raises `ValueError` when a name isn't in `allowed` (the message lists the
valid units), when a name is repeated, or when the list is empty.

Replace `start_unit` with `start_units(bl, options, allowed, unit_args)`. It
validates the whole list first, then starts each unit.

**Test**: `test/test_launch_units.py`:

- a single name
- several names, with their order kept
- extra whitespace
- an unknown name, a duplicate and an empty list each raise
- nothing is started when any name is bad

## TF40.2 — Launch files take `--options`

**Description**: In `launch/robot.launch.py` and `launch/remote.launch.py`,
replace the `unit: str = "slam"` argument with `options: str = "slam"` and call
`start_units`.

Update the docstrings: the usage lines, the argument docs, and the stale unit
list in `robot.launch.py`, which leaves out `announcer`. Check whether the
comment in `robot_nav.launch.py` needs the same change.

**Test**: the existing `test_launch_conventions.py` checks (documented
arguments, literal defaults) still pass. A new test checks that both files
declare `options` and no longer declare `unit`.

## TF40.3 — dome2 per-entry arguments

**Description**: In the sibling `dome2` repo:

- `launch/robot.launch.py` and `launch/remote.launch.py` change `{"unit": X}`
  to `{"options": X}`.
- Update `launch_options.py`'s comment, `stack/launch_inventory.md`,
  `stack/launch_conventions.md`, and dome2's tests that use `"unit"` as their
  sample argument.

This change is committed in dome2, separately from dome_nav.

**Test**: dome2's `test_launch_profiles.py` and `test_launch_conventions.py`
pass. The conventions check matches each per-entry argument against dome_nav's
launch signature, so it catches a stale `unit`.

## TF40.4 — Docs

**Description**: Move `README.md`, `process/02-doc/notes.md` (*Launch*) and
`process/02-doc/tunable_parameters.md` from `--unit` to `--options`. Add one
multi-unit example.

**Test**: `grep -rn -- '--unit' README.md process/02-doc/notes.md
process/02-doc/tunable_parameters.md launch dome_nav` finds nothing.

## TF40.5 — Test-writing pass

**Description**: Check that TF40.1–TF40.3 cover every case in F40 *Scope*.
Then run the whole dome_nav suite and dome2's launch tests. Run ruff on the
changed files.

**Test**: `python3 -m pytest test/` passes in dome_nav, and dome2's tests pass.

## TF40.6 — Live verify

**Description**: Run F40's *How to Demo* on the robot, on an isolated domain.

**Test**: manual; record the result here.
