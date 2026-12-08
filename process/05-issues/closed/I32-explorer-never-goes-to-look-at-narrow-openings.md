# I32 The explorer never goes to look at a narrow opening

**Date Created:** 2026-12-04

## Symptom

Run `f11b` (2026-12-04, robot and VM split) ended `EXPLORED_DONE`, 9 of 11
goals reached, with openings left unexplored. The user pointed at one of them
in RViz: (-1.46, 2.74), a gap in the top wall of the right-hand room.

## What was checked

The final map was rebuilt from the run's `no_target_last` snapshot and put
through the current explorer code. Leftover edges were rejected for three
reasons:

- **Too small.** The edge at the user's spot has 9 cells; `min_frontier_size`
  is 10.
- **Goal too near a wall.** The goal is placed `goal_inset` (0.3 m) back along
  the path, and nowhere else is tried. At the user's spot the best such goal
  is 0.18 m from a wall; the floor is 0.37 m. Openings B, C and D below fail
  the same way.
- **No path.** Areas A, F, I and L are behind gaps that measure about 0.31 m
  on the map. The path needs 0.34 m (twice `robot_radius`).

**A safe place to look from existed for most of them**: reachable, at least
0.37 m from a wall, and with a clear line to at least half of the edge.

| Area | Rejected because | Look from | Distance to edge | Edge cells seen |
|---|---|---|---|---|
| User's spot | too small, near wall | (-1.26, 2.46) | 0.34 m | 9 of 9 |
| A | no path | (-5.36, 5.06) | 1.06 m | 20 of 36 |
| B | near wall | (-10.41, 4.61) | 0.45 m | 22 of 27 |
| C | near wall | (-4.76, 4.31) | 0.40 m | 24 of 24 |
| D | near wall | (-3.86, -1.09) | 0.25 m | 21 of 21 |
| F | no path | (-4.66, 1.01) | 1.18 m | 14 of 19 |
| I | no path | (-4.66, 1.01) | 0.78 m | 15 of 15 |

L had no such place, but it is in the same nook as F and I.

## Latest theory

**A goal is always a place to pass through on the way in, never a place to
look from.** So an opening that looks too narrow from far away is ruled out
without a closer scan. The map has 5 cm cells, so a gap read as 0.31 m could
really be wide enough.

**The look is worth it even if the robot never fits** (the user's point). The
lidar sees through a gap the robot can't drive through, so the real walls
beyond it get mapped. The goal of exploring is the map, not having driven
everywhere.

## Proposed direction

1. **Drive up and look** (the user's idea). When an edge has no acceptable
   goal, or no path reaches it, send the robot to a safe place near it with a
   clear view. The scan maps the walls it can see; if it also shows a way in,
   normal exploration carries on through it.
2. **Do it as a last pass**, once no normal goal is left, so it doesn't slow
   the main exploration. Include edges under `min_frontier_size` here.
3. **Look once per opening.** Mark it as inspected after the look, or the
   robot will return to it forever. Look again only if the map there changed
   enough to offer a new view.
4. **Record what can't be entered** (the user's idea). If the look shows space
   beyond the gap but no way in, keep it as a known place that is too narrow to
   visit: where it is, where its entrance is, and how wide the gap measured.
   - The run can then end with "explored, plus these places seen but not
     entered", instead of a bare `EXPLORED_DONE`.
   - The label depends on the map and the robot's size, so a moved chair or a
     smaller `robot_radius` should clear it.
   - Open: where it is stored (with the saved map, so a later run knows it) and
     who shows it (the viz page, the announcer).
5. **Keep the safety limits.** The 0.37 m floor and `robot_radius` stay as
   they are; only the choice of where to stop changes.

**Measure of success:** more known area and fewer leftover edges at the end
of a run, for the extra time spent. Getting through a gap is a bonus.

## Test by hand (2026-12-04)

After the run ended, the user drove the robot to the missed spot, with slam
still running. It ended **through** the opening, at (-2.01, 3.06), which was
unknown on the run's final map.

- **The opening is passable.** The tightest point on the widest route from the
  main room is about 0.45 m, at (-2.06, 2.92). The path needs 0.34 m.
- **There is more space beyond it.** Known area went from 47.2 to 48.5 m², and
  the 9-cell edge became one of 234 cells, reaching at least y = 4.2.
- **The explorer would now carry on by itself.** Replayed on the new map from
  where the run ended, it has 56 acceptable edge cells and picks a goal at
  (-1.86, 3.22). On the old map it had none.

So here the run stopped at an open doorway. Because the robot drove through,
this does not show what a look from outside alone would have added. Areas A, B,
C, D and the F/I/L nook have not been tried.

## Second case: run f11d (2026-12-06)

A clean split run on a fresh map: 10 goals, 9 reached, `EXPLORED_DONE` at
48.5 m² known. It ended next to a narrow opening the user clicked in RViz at
(3.27, 0.74), with at least 0.75 m of open floor around it.

- **The edge was seen:** 21 cells along y ≈ 0.42, x ≈ 3.0 to 3.9, with an
  obstacle inside the opening at about (3.65, 0.3).
- **7 cells had a path; all were refused by the clearance floor.** Their goals,
  0.3 m back, had 0.18 to 0.23 m of clearance; the floor is 0.37 m.
- **14 cells had no path.**
- Found by replaying the explorer's filters on the run's `no_target_last`
  snapshot with the run's own tuning.

## Related

- **F47 (2026-12-06) implements this issue's proposed direction.** It does
  not need F32: look points are a second goal source inside the frontier
  algorithm.
- F32 (deferred) would allow other sources of goals besides frontiers.
- `EXPLORED_DONE` means no acceptable goal was left, not that everything was
  mapped.

## Evidence

On the VM: `~/.dome/telemetry/explore-2026-12-04-f11b.jsonl` and its
`.snapshots.jsonl` and `.decisions.jsonl`. Keep them: the last snapshot is the
natural test case, where the fix should pick a goal near (-1.26, 2.46).

Run f11d: `~/.dome/telemetry/explore-2026-12-06-f11d.jsonl` and its
`.snapshots.jsonl` and `.decisions.jsonl` on the VM. The second session
(from 10:47) is the clean run; the first failed on TF at startup.
