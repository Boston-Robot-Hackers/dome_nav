# TF48 Map builder: rooms and doors, for Feature F48

**Date Created:** 2026-12-08

Implements F48. Everything here runs offline on saved maps; no step moves the
robot.

## Status

| Step | Title | Status |
|---|---|---|
| TF48.0 | Amend the spec's scope | done (2026-12-08) |
| TF48.1 | Agree the output by hand | done (2026-12-08) |
| TF48.2 | Settle where a passage is cut | done (2026-12-08): rule A, the narrowest cut |
| TF48.3 | Door and room modules | done (2026-12-08) |
| TF48.4 | The builder command | done (2026-12-08) |
| TF48.5 | Record the known limits | done (2026-12-08): both limits stay as they are |
| TF48.6 | Write the tests | done (2026-12-08) |

Results of runs and measurements: `process/04-tasks/results/TF48-results.md`.

## TF48.0 — Amend the spec's scope

**Description**: `spec.md` gains a goal and a *Map products* section;
CLAUDE.md's scope line and `design-survey.md` §8 say the same.

**Test**: none; a document change.

## TF48.1 — Agree the output by hand

**Description**: Before any package code, make the rooms-and-doors file and
its picture for `base3` by hand from the probe's numbers, and change them
with the user until settled. Decide:

- the file's format, name and place beside the saved map;
- what a room carries (id, area, outline, doors) and what a door carries
  (position, width, end points of its cut, the two rooms);
- how ids are given, so the same floor gets the same ids on another map or
  says that it cannot;
- what the picture shows.

**Test**: none; the agreed file becomes the fixture for TF48.6.

## TF48.2 — Settle where a passage is cut

**Description**: On the seven maps, try the options in F48's open questions
(narrowest cut; cut nearest the smaller room; the passage as its own piece)
and show the user the pictures. Record the choice and why in the feature
file.

**Test**: the chosen rule puts `base2`'s cut at the same end as the other
five maps, or the feature file says why it need not.

## TF48.3 — Door and room modules

**Description**: Move the probe into the package as ROS-free modules, in the
style of F39: load a saved map; clean it (small clutter, small holes); find
candidate narrow places; keep the cuts that split the floor; label the rooms.
The area floor, the cut's longest width and the clutter sizes are named
constants with the reason beside each.

Check which of the probe's dependencies (`cv2`, `networkx`) the package
already declares, and declare what is missing.

**Test**: on a small hand-drawn grid of two rooms and a doorway, one door
and two rooms; on the same grid with a table beside the doorway, still one
door; on one open room, no door.

## TF48.4 — The builder command

**Description**: One command that takes a map name, runs the modules and
writes the agreed file and picture. It never changes the saved map. With no
`.pgm` for that name it stops and says so (I16: the export fails on some
runs).

**Test**: on a copy of `base3`, the command writes the agreed file; the
saved map's files are unchanged; a missing `.pgm` gives the stated message.

## TF48.5 — Record the known limits

**Description**: Run the command on every saved map with a `.pgm`. Record
in the results file what each gives, with `base1` as the worked example of a
map that finds no door. Build a small grid with two doors between the same
rooms and record what the rule does with it. Decide with the user whether
either limit needs work now or a follow-on issue.

**Test**: the two-door grid and its recorded result become a test in
TF48.6, so a later change to the limit is noticed.

## TF48.6 — Write the tests

**Description**: The tests named in TF48.3 to TF48.5, written once the
output and the passage rule have settled, plus the six reference maps as a
slower check if the map files can be kept as fixtures (decide here; they are
about 50 KB each).

**Test**: the full suite passes.
