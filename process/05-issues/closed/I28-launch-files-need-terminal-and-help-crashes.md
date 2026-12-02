# I28 Launch files need a terminal, and `--help` crashes

**Priority**: Low

**Date Created:** 2026-12-02

## Symptom

- Started without a terminal, the `nav2` unit's launch prints *"Input is not
  a terminal"*, aborts the upstream Nav2 include and leaves only an empty
  container.
- `bl <launch file> --help` on the same launch file crashes.

## What was checked

Seen during TF42.4 (`process/04-tasks/results/TF42-results.md`, *Seen on
the way*). The terminal requirement is noted in `notes.md` *Launch*. Not
investigated further.

## Latest theory

The terminal requirement comes from the upstream include, not from
`dome_nav`. It blocks starting the stack from a script or from an agent's
shell. The `--help` crash has no theory yet.

## Closed 2026-12-02 — moot

- **`--help` no longer crashes.** Tried on the Pi from a shell without a
  terminal: `bl dome_nav <file> --help` printed the usage text and exited 0
  for `robot.launch.py` (plain, with `--unit nav2`, and with `--options`),
  `remote.launch.py`, `robot_nav.launch.py`, `robot_explore.launch.py` and
  `sim_nav_full.launch.py`, and for `bl dome2 robot.launch.py`. What changed
  since TF42.4 was not looked into.
- **The terminal requirement** comes from the upstream Nav2 include and is
  documented in `notes.md` *Launch*. Nothing for `dome_nav` to change. It
  was not re-tested today.
