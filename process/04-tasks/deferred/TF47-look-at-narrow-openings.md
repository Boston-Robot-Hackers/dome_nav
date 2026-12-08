# TF47 Drive up and look at openings, for Feature F47

**Date Created:** 2026-12-06

**Deferred 2026-12-08** with F47; the reasons are in the feature file. Steps
marked "not done" below were not started, and no tests exist for the done
ones.

Implements F47 (from I32). Robot runs move the robot: they are manual, never
part of the plain test run.

## Status

| Step | Title | Status |
|---|---|---|
| TF47.0 | Prototype look points on the f11b and f11d maps | done (2026-12-06) |
| TF47.1 | Amend the spec's ending rule | done (2026-12-06) |
| TF47.2 | Look-point selection | done (2026-12-06); tests in TF47.9 |
| TF47.3 | The last pass in the explorer | done (2026-12-07); tests in TF47.9 |
| TF47.4 | Look once per edge | not done |
| TF47.5 | Seen but not entered | not done |
| TF47.6 | Telemetry, events and markers | not done |
| TF47.7 | Sim run | done |
| TF47.8 | Robot run | not done |
| TF47.9 | Write the tests | not done |
| TF47.10 | Docs | not done |

## TF47.0 — Prototype look points on the f11b and f11d maps

**Description**: Before any explorer code, a throwaway script reads the final
snapshots of runs f11b (2026-12-04) and f11d (2026-12-06) and marks, for each
settled edge, the look point the F47 rules would choose. Show them to the user
on the map and adjust the rules (clearance, line of sight, "half the edge",
nearest) until the user agrees they are the right places. Results go in
`process/04-tasks/results/TF47-results.md`.

**Test**: none; this is the agreed output the later steps build to. The
f11d opening at (3.27, 0.74) and I32's table are the cases to check by eye.

**Agreed (2026-12-06):** the user accepted the look points as drawn, an
edge minimum of 5 cells, and a cap on the last pass. Looking on the way was
replayed too; it becomes an option, off by default (F47 scope 3).

## TF47.1 — Amend the spec's ending rule

**Description**: Change `spec.md`'s *Ending* section: a settled edge ends the
run only once it has been looked at or has no look point. Add the "seen but
not entered" report, as decided in F47's *Decisions pending*.

**Test**: none (documentation). Needs the user's approval of the wording.

## TF47.2 — Look-point selection

**Description**: A pure function in the frontier code: given the map, the
path field, the clearance field and one edge, return its look point or none,
by TF47.0's settled rules. Reuses `clearance_field`, `path_distance_field`
and `bresenham_cells`. No ROS.

**Test**: synthetic grids: a gap narrower than the path rule with open space
behind it gets a look point in line with the gap; an edge seen only past a
wall corner gets none; the chosen point is reachable and above the floor.

## TF47.3 — The last pass in the explorer

**Description**: When normal selection is empty and every refusal is settled,
the algorithm returns look goals, nearest first, before the explorer may end
`EXPLORED_DONE`. A look also covers every other edge it sees half of. After
each look, normal selection runs first. A failed look goal is blacklisted like
any other. Parameters: `look_pass` (on/off), `look_max_count` (15) and
`look_max_s` (300), and `look_on_the_way_m` (0 = off): a settled edge whose
look point is within that path distance is looked at before the next normal
goal.

**Test**: algorithm-level, with a fake context: no look goals while a normal
goal exists; look goals once only settled edges remain; the session ends
only when no look goal is left or a cap is reached; `look_pass: false` keeps
today's behaviour; with `look_on_the_way_m` 1.0 a near look comes before a
normal goal, and with 0 it never does.

## TF47.4 — Look once per edge

**Description**: Remember inspected edges for the session, by position. Look
again only when the known cells near the edge have changed by more than a
threshold, chosen from TF47.0's maps.

**Test**: an inspected edge isn't offered again on an unchanged map; it is
offered again after the cells around it change past the threshold.

## TF47.5 — Seen but not entered

**Description**: After a look, an edge that is still settled and has free space
beyond its gap is recorded: centroid, entrance, gap width. Reported at the
session's end in a new `unentered` list in the `ExploreArea` result
(`dome_nav_msgs`; rebuild `dome_mission`). Kept for the session only.

**Test**: a synthetic map with a room behind a 0.30 m gap produces one record
with the right gap width; a dead-end edge produces none.

## TF47.6 — Telemetry, events and markers

**Description**: `look_sent` and `look_result` events in `explore-*.jsonl`, the
list in `session_end`, a spoken summary through the event announcer, and look
points as markers on the viz page.

**Test**: event payloads carry the fields the replay tools need; the announcer
text for zero and for some unentered places.

## TF47.7 — Sim run

**Description**: Run exploration in sim on a world with a narrow doorway, with
`look_pass` on and off, and compare known area and leftover edges.

**Test**: run by hand; record both runs' numbers in the results file.

## TF47.8 — Robot run

**Description**: The F47 demo: split runs with new map names in the f11b and
f11d area, one with `look_on_the_way_m` 0 and one with 1.0, to choose its
default. Manual: it moves the robot.

**Test**: by hand, against F47's expected output. Record the run in the
results file.

## TF47.9 — Write the tests

**Description**: Write the tests named in TF47.2 to TF47.6 once the behaviour
has settled, and run the whole suite.

**Test**: the suite passes.

## TF47.10 — Docs

**Description**: README and `notes.md`: what the last pass does, the
`look_pass` parameter, and how to read the new events.

**Test**: none (documentation).
