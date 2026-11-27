# Design note: orderly, room-by-room exploration for an indoor robot

Status: **proposal for external evaluation**. Nothing here is implemented.
Written 2026-11-26. This note is self-contained; no other file is needed to
read it.

## 1. What you are being asked to do

Evaluate whether the approach in section 5 is a good way to fix the problems
in section 4, and say what is wrong, missing or unrealistic. Section 8 lists
the specific questions. Be critical: the author's own critique (section 6) is
a starting point, not a ceiling.

Claims marked **[unverified]** were not checked against code, logs or
hardware. Treat them as hypotheses.

## 2. System context

- A small wheeled indoor robot (DOME) with a **2D lidar** and an OAK-D depth
  camera. The lidar's range and angular resolution are **[unverified]**. The
  compute is a Raspberry Pi; a laptop VM on the same wifi can run some nodes.
- ROS 2 Kilted. SLAM is `slam_toolbox` (online, with loop closure, so the map
  can deform after the fact). Navigation is Nav2 (SmacPlanner2D, MPPI
  controller).
- The exploration node asks an **algorithm** for one goal at a time, sends it
  to Nav2, and waits for a result. It has watchdogs: a goal times out after
  25 s, and is abandoned after 20 s without progress.
- Failed goals are added to a **blacklist** (a radius of 0.5 m around the
  goal). Three failures from the same pose stop the session as "wedged".
- The algorithm is pluggable. Everything below concerns the algorithm only.

## 3. The current algorithm

Classic **frontier-based exploration** (Yamauchi, 1997). Each time the robot
has no active goal:

1. Take the occupancy grid (`-1` unknown, `0` free, `100` occupied).
2. Find free cells adjacent to unknown cells, step 2 cells inward into known
   free space (so goals are reachable), and group them into connected
   clusters.
3. Drop clusters with fewer than 15 cells, and cells within 0.5 m of a
   blacklisted goal, closer than 1.3 m to the robot, or too close to a wall
   (clearance below robot radius + 0.05 m).
4. Score every remaining cell as a weighted sum of min-max-normalised costs:
   distance to a **preferred goal distance of 1.0 m**, and a clearance bonus.
   An optional novelty term counts unknown cells on the straight line to the
   goal.
5. Pick the lowest cost, pull it 0.3 m back toward the robot, send it.
6. No frontiers at all means "done". Frontiers exist but all are filtered
   means "blocked"; after 14 ticks the blacklist is cleared once, then the
   session ends as blocked.

The function sees only: the grid, the robot position, the blacklist, the
start position and a few shared parameters. It returns one goal. It has **no
memory** between calls, no costmap, no path distance and no history.

## 4. Observed problems

From the author's runs on the robot:

- **P1. Back-and-forth.** The robot travels across rooms and back, rather than
  finishing one area before leaving it.
- **P2. Dirty corners.** Where a wall is mostly mapped, small gaps remain
  unknown. They become frontier targets. When the robot approaches, the goal
  times out or aborts, the area is blacklisted by radius, and later ticks
  return to the same area.
- **P3.** One run ended wedged against an obstacle that sits below the lidar
  plane. The lidar cannot see it, so no goal choice can avoid it.

Hypotheses for P1 and P2, **[unverified]**:

- The 1.3 m minimum goal distance excludes nearby gaps and pushes the robot to
  farther ones, and the 1.0 m preferred distance has no notion of "continue
  from where I just was".
- A gap whose unknown cells the lidar cannot resolve (narrow crack,
  sub-plane obstacle, glass) stays a frontier forever; the blacklist only
  suppresses a radius, not the gap.

## 5. Proposed approach

The behaviour the author wants, in their words: find the outline of the room,
roughly, and drive the perimeter; notice doors and openings to other rooms;
once the perimeter is visited, come into the space and map any obstacles
inside it; when that seems done, go through an opening into the next room.

### 5.1 Model

- **Rooms and doors.** Free space is segmented into rooms joined by doors. A
  door is a narrow neck of free space whose clearance lies between the robot
  width and about 1.2 m, found with a distance transform of the grid. Each
  door is `unvisited` or `traversed`.
- **Per-room phases:**
  - `PERIMETER`: goals at a fixed standoff (about 0.5 m) from the wall, taken
    in one fixed direction along the wall contour. The next goal is the one
    contiguous with the last along the contour, not the nearest.
  - `INTERIOR`: sweep free cells not yet *observed* until about 95% of the
    room's free floor is observed. A cell is observed when a visited pose had
    line of sight to it within lidar range. Islands (furniture) get circled.
  - `TRANSITION`: drive through the nearest unvisited door and start
    `PERIMETER` in the new room.
- **Done** when no unvisited doors and no real openings remain.

### 5.2 Closing unresolvable gaps

Reaching a frontier is not required, only seeing it. Choose a viewpoint
within lidar range with clear line of sight on the current map. If the
frontier is still unknown after being observed from there, the sensor cannot
resolve it, so close it **permanently** rather than blacklisting a radius.
Also ignore unknown pockets below a minimum enclosed area, and treat gaps
narrower than the robot as non-doors.

### 5.3 What the algorithm interface would need

- **Memory** across calls (phase, room graph, observed cells). The node
  currently re-calls the algorithm up to 8 times per tick when it rejects a
  candidate, so the contract must say "one call per goal".
- A **goal-result hook** (reached, failed, timed out) so the algorithm learns
  outcomes directly instead of inferring them from the blacklist.
- A **pose trail**, either accumulated by the algorithm or supplied by the
  node.
- No costmap needed for a first version; clearance comes from the grid.

The grid work (contours, segmentation, door detection, observation tracking)
is pure Python, with no ROS dependency, so it can be developed and tested
offline.

## 6. The author's own critique

**Fundamental**

- **Circularity.** Perimeter-first needs a known room, and the room is only
  known after the perimeter is driven. Mid-run, "the perimeter" is the known
  wall contour touching unknown space, so the scheme reduces to frontier
  following with a different ordering.
- **Door detection.** Distance-transform necks need known space on both
  sides. From inside a room the far side is unknown, so a door looks like any
  gap and must be classified by width, which is the same ambiguity as P2.
  Closed doors look like wall; doors seen obliquely look narrower.
- **Sensor mismatch.** A 360° lidar at a room's centre sees most of a convex
  room's floor plane at once. Driving the perimeter to learn what one spin
  shows may be slower, and the `INTERIOR` phase may be nearly empty: what
  remains unknown is mostly shadow behind furniture, which is a frontier
  again. Perimeter following is the classic answer for short-range sensors.
  **[unverified for this lidar]**
- **Sub-plane obstacles (P3)** cannot be mapped by driving anywhere, so no
  ordering fixes them.

**Practical**

- **Real rooms are messy:** open-plan spaces with no wall between rooms,
  corridors that blur "door" and "room", furniture that makes the standoff
  contour jagged or disconnected, narrow places where a 0.5 m standoff from
  both walls collapses, and glass or dark surfaces that leave map holes.
- **Stale state.** `slam_toolbox` corrects the map on loop closure, so stored
  map-frame state (closed gaps, observed cells, room graph, traversed doors)
  can drift out of alignment. Safer: recompute from the current map each
  tick and keep only small anchored memory.
- **False closure.** "Seen and still unknown, so close it" can permanently
  lose a real doorway if the map was wrong or the view was poor. It needs
  margins and a way to reopen.
- **Brittle sequencing.** A strict sequence stalls when one goal is blocked
  (a chair across an arc). "Skip and return later" reintroduces
  back-and-forth.
- **Navigation stack stress.** Driving along walls puts the robot inside
  inflation zones, where the author has already seen wedging, start-occupied
  failures and wall-standoff problems.
- **Completeness.** A plain frontier sweep is still needed at the end to
  guarantee nothing was missed, so the room layer is a prioritiser over
  frontier detection, not a replacement.

## 7. Pieces ranked by value and risk (author's estimate)

| Piece | Value | Risk |
|---|---|---|
| Close gaps observed from close range | High | Low |
| Continuity ordering (prefer goals near the last one) | High | Low |
| Door detection by gap-width classification | Medium | Medium |
| Room segmentation on partial maps | Medium | High |
| Perimeter standoff driving | Uncertain | High |
| Interior coverage phase | Doubtful | Medium |

## 8. Questions for the evaluator

1. Is the proposed design coherent, or does it contradict itself? Where?
2. Which of the author's critique points are overstated, understated or
   wrong?
3. What failure modes are missing from section 6?
4. Given a 360° 2D lidar, is perimeter-first ever better than next-best-view
   (choose the viewpoint that reveals the most unknown area)? Under what
   conditions?
5. Is there an established method that already solves P1 and P2 (room or
   topological exploration, coverage planning, information-gain with
   hysteresis) that should be adopted instead of designed from scratch?
6. Is the "observed from close range, so close permanently" rule sound? How
   should it handle map deformation from loop closure?
7. How should room or door detection work on a partially built map, given the
   circularity in section 6?
8. What is the smallest experiment that would tell us whether this approach
   beats tuning the current algorithm (for example `min_frontier_dist`, a
   continuity term, gap closure)? Which metrics?
9. A closed-loop offline simulator (ray-cast lidar on a grid map, teleport to
   goals, no ROS) is the proposed way to compare algorithms. Is that
   sufficient, or would it hide the failures that matter (Nav2 behaviour,
   localisation drift)?
10. What would you build first, and what would you not build at all?

## 9. Out of scope

- Semantic exploration (finding labelled objects) and mission sequencing.
- Low-obstacle detection from the depth camera.
- Multi-robot exploration.
- Returning a ranked list of candidates from the algorithm (a possible
  interface follow-up).
