# CLAUDE.md

This file provides guidance to Claude Code when working with code in this repository.

Read and follow all rules in the `.claude/` folder:
- @.claude/process.md — development workflow, feature/task tracking rules, and
  agent model selection
- `process/02-doc/current.md` — session handoff; only the `## Open` section
  matters for new work, see `process/02-doc/history.md` for the completed-work
  log
- `process/02-doc/notes.md` — semi-permanent project notes

Before writing or reviewing code, read and follow `.claude/style_guide.md`
(coding standards, style rules, and review checklist) — apply it yourself
before committing; do not substitute a generic/plugin review for it.

We are developing dome_nav, a ROS2 navigation package that wraps slam_toolbox
and Nav2 for the DOME robot. All process files live under `process/`: literate
docs in `process/01-literate/`, project docs in `process/02-doc/`, features in
`process/03-features/`, tasks in `process/04-tasks/`, issues in
`process/05-issues/`, and the spec at `process/02-doc/spec.md`.

dome_nav is navigation **primitives only** (F35): SLAM, Nav2, frontier explore
exposed as the `ExploreArea` action (`dome_nav_msgs`). It also builds **offline
map products** from a saved map (F48: rooms and doors; spec, *Map products*).
Mission sequencing and go-to-label live in the sibling **dome_mission**
package, which owns `/intent`. dome_nav never depends on `dome_semantic_msgs`.

## Larger project

This repo is part of the DOME larger project; **dome2 is the lead repo**.
The rank file is the only ranking of open work across the DOME packages.
Only the user changes it: propose a change and wait.

- **Rank file:** `~/ros2_ws/src/dome2/stack/backlog-rank.md`
- **Backlog command:** `make -C ~/ros2_ws/src/dome2 backlog`

## Commands

ROS 2 package: no Makefile, and `uv` is not installed on this machine.

- Build: `colcon build --packages-select dome_nav` (from `~/ros2_ws`)
- Tests: `python3 -m pytest test/` (from the repo root)
- Lint: `ruff check` / `ruff format --check` — on changed files only, never
  the whole repo
- Launch: `bl dome_nav <file>.launch.py ...` — see `process/02-doc/notes.md`
  *Launch*

## Modules with no literate doc

These get no doc in `process/01-literate/` and are never reported stale
(user, 2026-12-15): everything under `scratchpad/` (throwaway trial scripts).

## Session Start

At session start, read `process/02-doc/current.md`'s `## Open` section for status and
next steps. If it is unreadable, fall back to `git log --oneline -15` and say
so. (The `/start` skill already does this in more depth — use it when
available; this is the fallback.)

## Workflow & Approval Gates

Do not run tests, commits, or multi-file changes until the user has explicitly
approved the plan. Present the plan, wait for "go", then execute. Never jump ahead
of a process gate.

- **Stuck-loop rule**: if the same tool call fails or returns unchanged output
  twice, stop retrying. Report the failure, what was tried, and a proposed
  workaround (e.g. `cat` via Bash instead of Read), then wait for direction.

## Accuracy Rules

Never state a fact about the environment (model backend, Docker availability,
schema semantics, file existence) from naming conventions or inference. Read the
config/file first, then state the finding and cite the source. If you cannot
verify, say "unverified" explicitly.

## Environment & Data Access

This checkout may not include required credentials or data files. Before any
live external-system or data-extract work, check for these and stop with a
short list of what's missing instead of improvising.

## Hazards before any edit

- Copy-install: run `colcon build --packages-select dome_nav` after every
  source edit, or ROS runs the stale installed copy.
- Stale nodes / `gz sim` cause TF and clock collisions; audit with `ps` and
  `kill -9` rather than `pkill -f`.
- `robot_nav.launch.py` does not work: its Nav2 params were never migrated to
  Kilted (F36 TF36.3 replaces them).

## Write Safety

Treat any live external system (database, API, SaaS platform) as read-only by
default. Do not write, update, or delete data through a live integration
unless the user has explicitly approved it. If the project has a dedicated
read-only client/wrapper, use it exclusively — do not construct or reach
through to the raw client elsewhere. If a task seems to need a write, stop
and ask; it is rarely the right default.

## Tone

No flattery, no praise openers ("Great question!", "You're absolutely right").
Lead with the answer or the finding. Be direct and terse.
