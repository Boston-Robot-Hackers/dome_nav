# Design note: exploring by the skeleton of the map

Date: 2026-11-27

Status: **idea**. Nothing filed, nothing built. It came from a brainstorm on
using the map built so far as a guide, rather than only scoring frontier
targets one at a time. It sits alongside `design-exploration-proposal.md` and
is not part of it.

## 1. The problem it addresses

The current loop is greedy:

- find the frontier cells;
- score each one locally (distance, clearance, novelty);
- drive to the best one and repeat.

Nothing asks what *shape* the map has. So the robot can leave half a wing
unexplored to chase a slightly better score elsewhere. That is one source of
P1, the back-and-forth.

**The idea:** reduce the known free space to a graph of its centre lines.
Then pick goals by reasoning on that graph: finish the branch you are in
before going back through a junction.

## 2. What the skeleton is

Erode the free space from every side at the same rate, like a grass fire lit
at every wall. Where fires from opposite walls meet, they leave a thin line
down the middle of every corridor and room. That line is the *skeleton*, also
called the medial axis or the generalised Voronoi diagram.

Every point on it is as far as possible from the nearest walls, so it is also
a safe driving line.

```
 ##########        ##########
 #........#        #...|....#
 #........######   #...|######
 #.................#...+---------F   <- branch ends at a frontier
 #........######   #...|######
 #........#        #...|....#
 ####..####        ####|#####
     ..                F             <- another frontier
```

The skeleton becomes a graph:

- **Nodes:** junctions (three or more branches meet) and endpoints.
- **Edges:** the skeleton paths between nodes, each labelled with its length
  and its narrowest clearance.

## 3. How it is computed

1. Take the occupancy grid. Treat occupied *and unknown* cells as "not free".
   Optionally inflate the occupied cells by `robot_radius` first.
2. Fill small islands (section 6) on this decision copy of the map only.
3. Run a distance transform: each free cell gets its distance to the nearest
   non-free cell.
4. Thin the free region to a one-cell-wide skeleton, for example with
   Zhang–Suen thinning or the ridge of the distance transform.
5. **Prune spurs.** Jagged walls sprout short side branches. Drop any branch
   shorter than about 0.5 m that ends without a frontier.
6. Walk the skeleton pixels and extract nodes and edges.
7. **Attach frontiers.** Map each frontier cluster to the nearest skeleton
   point it can reach. Because unknown counts as wall in step 1, branches tend
   to run straight to the openings, so this is usually a branch end.

### Cost

A 20 × 20 m map at 5 cm resolution is 160k cells. A distance transform plus
thinning should take tens of milliseconds, which is fine on the Pi.
**Unverified:** it needs a benchmark.

It needs `scipy` and `scikit-image`, or an equivalent. **Unverified** whether
the robot has them.

## 4. How exploration uses the graph

The robot locates itself at its nearest skeleton point. Goal choice becomes a
graph question.

### Finish the current branch first

Treat the graph as a tree rooted at the start pose. Prefer frontiers in the
subtree the robot is in now. Only cross back through a junction when that
subtree has no frontiers left.

This is *depth-first exploration*. It targets P1 directly, without the risk
of room segmentation.

### Cost along the graph, not straight-line distance

Graph distance is a cheap stand-in for real path length. It covers much of
what the proposal's B1 (path distance) wants, with structure on top.

### By-products

- **Doors fall out of the shape.** A junction where a narrow edge joins two
  wide regions is a doorway. Rooms emerge without segmenting anything.
- **Dead branches.** A branch that ends in a wall with no frontier is
  finished. The robot need never go there again, with no memory kept.

## 5. Cold start

### Before the first map

Before `slam_toolbox` publishes its first `/map`, there is nothing to plan on
with *any* algorithm, the current frontier one included. The explorer waits
for the first map. The skeleton doesn't change that.

### After the first scan

One 360° scan paints a star-shaped patch of free space, out to about 10 m or
the nearest walls. Everything outside is unknown, so it counts as wall. The
skeleton of that patch is its medial axis: branches run from around the robot
toward the openings, which are exactly the first frontiers.

```
        ?????????????
     ???......F......???        F = frontier (opening into unknown)
   ??#####....|....#####??
   ??#        |        #??      # = wall seen in the first scan
   ??#  ------R------  #??      R = robot, the root of the tree
   ??#        |        #??
   ??#####....|....#####??
     ???......F......???
```

So the very first decision is already a branch choice ("go up the north
corridor"), and the depth-first rule applies from step 1.

### Degenerate first maps

- **Open space with nothing in range.** The patch is a disk bounded only by
  the lidar's range. Its skeleton shrinks to about one point, with no branches.
- **Wedged at the start** (F29, I17). The robot is off the skeleton; attach it
  to the nearest skeleton point. If inflation leaves its own cell with no free
  space, it is the same start-wedge problem the current algorithm has. The
  skeleton doesn't solve that.
- **Tiny regions.** Thinning is noisy on them.

**Rule:** fall back to plain frontier scoring until the skeleton has at least
two branches.

### Growth

The skeleton is rebuilt from scratch at every decision. Branches lengthen into
newly seen space and new junctions appear. The root stays at the start pose.
The robot's current branch is whichever one it is on now.

## 6. Islands in the middle of a room

The skeleton goes around an island on both sides and joins up again past it.
So **every island becomes a loop** in the graph.

```
 #################
 #...............#
 #..----+----....#
 #..|  ###  |....#      ### = island (table, sofa, kitchen island)
 #..|  ###  |....#
 #..----+----....#      two routes between the + junctions
 #.......|.......#
 ########|########
```

A loop breaks the tree: there's no single subtree the robot is in, and a
frontier behind the island can be reached both ways.

### Three sizes, three treatments

| Island | Example | Treatment |
|---|---|---|
| **Clutter** | chair legs, bins, cables | Erase occupied groups below a size threshold (e.g. 0.3 m across) before building the skeleton |
| **Medium** | a table, a sofa | Collapse any loop whose enclosed area is below a threshold into one node |
| **Large** | a kitchen island, a block of desks, a stairwell | Keep the loop; build a *shortest-path tree* from the robot, so each side belongs to the branch that reaches it soonest |

**The filtering applies to the decision map only.** Nav2's costmaps still
contain every obstacle. The skeleton picks *which goal*, never *the path*.

### Islands appear late

At first the robot sees only an island's near side. The far side is unknown,
so the island merges with the unknown region: no loop yet, just a branch on
each side toward frontiers.

Once the robot gets around it, the two branches suddenly join into a loop.
The topology changes in one step, and branch assignments can flip.

**Hysteresis:** once committed to a frontier, don't switch goals because a
rebuild moved it to the other side of a loop, unless the gain is clear.

### Islands make shadows

The area right behind an island is often a *shadow frontier*: unknown because
the island blocks the lidar, not because it is far away. It sits on the loop
around the island, and the loop is the route that clears it. Small sealed
shadow pockets are dropped by the proposal's B3 filter.

### Lidar quirks

- **Tables** usually show only as four leg dots in the lidar plane. Clutter
  filtering erases them from the decision map; Nav2 still avoids the legs.
- **Low obstacles** below about 0.1 m never reach the map (F37), so they don't
  affect the skeleton. That is neither better nor worse than today.

## 7. Why it suits this robot

- **Stateless.** Rebuilt from the current map at every decision, so SLAM
  deformation and loop closure leave nothing stored to go stale. That was the
  main worry with rooms and memory in `design-exploration-review.md`.
- **Partial maps are fine.** Unknown is just "wall for now". Branches extend
  as the map grows; nothing commits early to what a room is.
- **It fits F39.** Grid in, goal out: testable ROS-free on synthetic and
  recorded maps, and replayable with the proposal's stage A decision log.

## 8. Pitfalls

- **Big open rooms** give odd skeletons, a star or a loop inside one room.
  They don't break depth-first, but nodes there mean less. Prune by clearance.
- **Clutter** creates spurs and loops; handled by section 6's size filter.
- **Loops** make "subtree" ambiguous; handled by the shortest-path tree.
- **Instability:** a small map change can move a frontier to another branch.
  Handled by hysteresis.
- **Thin-wall leaks:** a one-cell lidar-dropout gap makes a fake edge. Require
  edge clearance of at least `robot_radius`, the same rule as B1.

## 9. Relation to the exploration proposal

- **Overlaps B1** (path distance): graph distance is a cheap approximation.
- **Overlaps D2** (continuity): branch commitment is a structural form of it.
- **Uses A2** (decision replay) for evaluation.
- **Uses B3** (sealed pockets) for shadow pockets behind islands.

If the proposal's section 3 hypothesis is right, a simple normalisation fix
removes much of P1. The skeleton would then be about quality, not repair.

## 10. How to try it

1. **Offline probe.** Build the skeleton and graph from saved `.pgm` maps or
   posegraph snapshots, and visualise them. Does a real DOME map give a clean
   graph? No change to the running pipeline.
2. **Replay.** Score old decisions with "graph distance + branch commitment"
   and compare them with what the robot actually did. Needs stage A's
   decision log.
3. **Integrate.** Only then, add it as an alternative algorithm behind the F39
   interface, and compare it with the frontier scorer in sim and on the robot.

### What the probe should measure

- Skeleton and graph build time on the Pi.
- How many loops real maps produce, before and after clutter filtering.
- Whether the size thresholds separate clutter from real islands cleanly.
- How often the topology flips between consecutive maps in a recorded run.
  That number says whether hysteresis is enough.
- How often first scans are degenerate (section 5's fallback).

## 11. Other ideas from the same brainstorm

Not developed here; recorded so they are not lost.

- **Tour planning:** order all frontiers as an approximate shortest tour
  (as in TARE or FUEL), not greedy next-best. Builds naturally on the graph.
- **Expected gain behind each frontier:** ray-cast into the unknown, or size
  the connected unknown blob it opens onto. Generalises B3.
- **Why a frontier exists:** range limit, occlusion shadow, lidar dropout or
  too-narrow gap. Each needs a different action; dropouts can be parked at
  once.
- **Building priors:** dominant wall directions (Hough), gaps in straight
  walls as likely doors, walls that continue into the unknown.
- **Map completeness:** done when free space is enclosed and the frontiers
  left are only leaks; a principled `EXPLORED_DONE`.
- **Active SLAM:** when the pose graph goes long without a loop closure,
  revisiting a known place can beat a new frontier.

## 12. Open questions

- Pursue the offline probe now, or after the proposal's stage A?
- Do `scipy` and `scikit-image` exist on the robot, or is a pure-numpy
  thinning needed?
- Skeleton on the raw grid, or on a downsampled one (e.g. 10 cm) for speed
  and less noise?
