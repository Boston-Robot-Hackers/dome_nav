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
