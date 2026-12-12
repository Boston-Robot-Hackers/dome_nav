# I35 A goal at the map's edge floods the log with NavFn errors

**Priority**: Low

**Date Created:** 2026-12-10

## Symptom

During one goal, Nav2's NavFn planner logged `worldToMap failed: mx,my:
303..306, ..., size_x,size_y: 303,303` about 80 times a second: **4,400
error lines in 55 s.** The goal was still reached.

## What was checked

dome2 F06's `house` world on the VM, run `house1`, log
`~/.ros/log/2026-12-10-10-30-17-343404-vm-583080/launch.log`:

- The errors run from 10:40:00 to 10:40:55, exactly the span of **goal #25**
  at map (7.32, -7.16), `REACHED after 55.6s`.
- The map is 303 x 303 cells at 0.05 m, origin (-7.552, -9.471), so its
  east edge is map x 7.60. Goal #25 sits 0.28 m from it, about 0.2 m from
  the house's east wall, in the store room's corner.
- The message is in `libnav2_navfn_planner.so` (found with `strings`). The
  failing cells are columns 303 to 306, rows 36 to 55: just past the edge.

## Latest theory

Unverified. NavFn searches around the goal, up to its tolerance, for a
reachable cell, and the search reads cells past the costmap's edge. It logs
each miss, and replans on every behaviour-tree tick. The explorer picked a
frontier cell at the map's edge: the free cells along the outer wall border
the unknown beyond the map.

Fix options: the explorer rejects goals within the planner's tolerance of
the map's edge, or the global costmap is padded past slam's map. Either
would also stop an unreachable goal at the edge.

## Deferred (2026-12-12)

Only a log problem so far: one goal, in one sim run, and the goal was
reached. The robot's own logs since 2026-12-04 hold no `worldToMap failed`
line (in split runs Nav2's log may be on the VM instead).

Rejecting goals near the map's edge could throw away useful frontiers, a
poor trade for a quieter log.

**Reopen if** a goal at the map's edge fails or times out, or the flood
shows up in a robot run and loads the Pi.
