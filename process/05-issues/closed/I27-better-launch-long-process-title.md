# I27 `better_launch` leaves every argument in the process title

**Priority**: Low

**Date Created:** 2026-12-02

## Symptom

ROS names a node's log file after the process title, and `better_launch`
fills the title with every launch argument. With a long argument list the
log file name passes the file-system limit and the launch aborts with *"File
name too long"*.

## What was checked

- Hit on the VM on 2026-11-30 by `sim_nav_full.launch.py` (261
  characters); fixed there by setting a short process title
  (`setproctitle`), recorded in `process/04-tasks/chores.md` and `notes.md`
  *Sim troubleshooting*.
- Other launch files were not changed.

## Latest theory

Any launch file with a long argument list can hit the same limit. Either
apply the same short title to each, or fix it once in `better_launch`. The
launch files are moving to `dome2` option sets, so check there first.

## Closed 2026-12-02 — moot

Fixed in the one launch file that hit the limit (`sim_nav_full.launch.py`)
and documented in `notes.md` *Sim troubleshooting*. No other launch file has
hit it. Reopen if one does.
