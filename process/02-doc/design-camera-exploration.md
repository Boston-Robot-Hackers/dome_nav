# Design note: camera-advised exploration for a small indoor robot

Status: **proposal for external critique**. Nothing here is implemented.
Written 2026-11-26. This note is self-contained; no other file is needed.

## 1. What you are being asked to do

Critique this design and **improve it**. Say what is wrong, missing,
over-built or unrealistic. Propose a better design where you see one, including
a completely different one.

- Claims marked **[unverified]** were not checked against hardware, logs or the
  original source. Treat them as hypotheses.
- All constants in section 6 are **guesses**, not tuned values.
- Section 9 is the author's own critique. It is a starting point, not a limit.

## 2. Goal

- Explore a home of several rooms and build a map of the whole space.
- The robot need not drive everywhere, only far enough for the map to capture
  walls and obstacles.
- The original wish: **a very different algorithm that relies on the camera,
  not on lidar frontiers, to decide where to drive.**
- The design below retreats from that wish. Section 5 says why. Challenge that
  retreat if you think it is wrong.

## 3. System context

### Robot

- Small wheeled indoor robot, radius about 0.16 m (planner uses 0.17 m).
- **2D lidar**, scan plane about 0.105 m above the floor. Range and angular
  resolution **[unverified]**.
- **OAK-D depth camera**, about 0.075 m above the floor, tilted 5° down, forward
  facing (values from the robot description file, accuracy **[unverified]**).
- Exact camera model **[unverified]**. For an OAK-D Lite, vendor listings give
  roughly 69° horizontal and 55° vertical for color.
- Raspberry Pi on board. A laptop VM on the same wifi can run some nodes. The
  wifi link has an open, undiagnosed problem: the robot becomes unreachable for
  minutes during runs that split nodes across the two machines.

### Software

- ROS 2 Kilted. `slam_toolbox` online SLAM with loop closure, so **the map can
  deform after the fact**.
- Nav2 for navigation (SmacPlanner2D planner, MPPI controller).
- An exploration node asks a pluggable **algorithm** for one goal at a time and
  sends it to Nav2. The algorithm is pure Python with no ROS imports.

### Algorithm interface today

- Input per call: occupancy grid, grid geometry, robot position, blacklist,
  start position, two shared parameters.
- Output: one goal point, or "blocked", or "done".
- No costmap, path distance, goal result, image or orientation.
- The node may call the algorithm **up to 8 times per tick**, adding rejected
  candidates (outside the costmap, or in lethal cost) to the blacklist.

### Node behaviour that constrains any algorithm

- A goal is cancelled after a **fixed 25 s**, regardless of distance.
- A goal with no progress for 20 s is abandoned.
- Failed goals are blacklisted with a 0.5 m radius.
- Three no-progress failures from one pose end the session as "wedged".
- After 14 ticks with no usable goal, the blacklist is cleared once; then the
  session ends as "blocked".

## 4. Current algorithm and observed problems

### Current algorithm

Frontier exploration (Yamauchi, 1997):

- Find free cells near unknown space and cluster them.
- Drop clusters under 15 cells, and cells closer than 1.3 m, near a blacklisted
  point, or too close to a wall.
- Score cells by **straight-line** distance to a preferred 1.0 m, plus a
  clearance bonus.
- No memory between calls.

### Problems seen on the robot

- **P1, back-and-forth.** The robot crosses between rooms instead of finishing
  one area first.
- **P2, dirty corners.** Small unresolved gaps stay as targets. Goals near them
  time out or abort, and the robot keeps returning to the same area.
- **P3, low obstacles.** One run ended wedged on an obstacle below the lidar
  plane.

Causes of P1 and P2 have **not** been established from logs. Candidates:
straight-line scoring, the 1.3 m minimum distance, no memory, radius
blacklisting, the fixed timeout, and Nav2 tuning.

## 5. The idea that was rejected, and why

### Camera-only exit seeking

At each stop: take stills through 360°, ask a vision-language model for ways
into new space, place those exits on the map, keep a graph of places and exits,
take exits depth-first, finish when none remain.

### Why the author rejected it

- **Errors are not symmetric.** A false exit wastes one drive. A missed exit
  loses a room, and the robot reports success. As an illustration only: 90%
  independent detection over six doorways finds all of them about 53% of the
  time.
- **Image-to-map placement is fragile.** A pixel plus noisy depth must become a
  map point.
- **The lidar already finds openings.** It sees all around and probably farther
  than the stereo depth **[unverified]**.
- **Merging exits seen from different places** is hard, especially when loop
  closure moves the map.

## 6. Proposed design

### Principle

**Geometry decides what can be explored. The camera adds obstacle geometry
(6.0) and advises on order (6.4). No camera verdict ever removes a
candidate.**

If the judge is wrong, slow or offline, the robot loses efficiency but loses no
candidate. False depth obstacles are a different risk: they can block a real
path.

### 6.0 Camera depth as a second obstacle sensor

The lidar sees one horizontal slice. The depth camera can detect obstacles
**below that slice, and above it up to the robot's height** (robot height
**[unverified]**). This is a geometric measurement that needs no model or
judge.

- Depth becomes a point cloud, filtered to the height band from just above the
  floor to the top of the robot.
- Points feed the **local costmap**, so the controller avoids them. A planned
  but unbuilt feature in this project covers this much.
- They must also reach the **global planner and the candidate search**.
  Otherwise paths and candidates keep running through obstacles only the camera
  has seen. The global costmap currently uses the static map only.
- That needs a **persistent obstacle layer** kept beside the lidar map, since
  the SLAM map will never contain these obstacles. Marks are cleared when the
  camera later sees through them.
- The finished map reports them as a separate layer.
- A candidate made unreachable by a depth obstacle is parked, not removed.
- It must stay optional: without depth, the robot runs on lidar alone.

Known limits:

- **Forward only.** Turning and backing up stay blind outside the lidar slice.
- Stereo depth has a minimum range and struggles with blank, dark, shiny and
  transparent surfaces **[unverified for this unit]**.
- With the camera this low, a small tilt or calibration error can mark the
  floor as an obstacle, or hide a thin one.
- Converting depth and updating costmaps adds load on the Pi **[unverified]**.
- Stored marks drift when loop closure moves the map.

### 6.1 Candidates

- Rebuilt from the current map at every decision.
- Frontier clusters, as today, with nearby clusters merged.
- Each gets a **viewpoint**: a reachable free cell from which the cluster is in
  line of sight.
- **Path length** comes from a grid search over known free space inflated by the
  robot radius. It replaces straight-line distance.
- No minimum goal distance.

### 6.2 Ordering

Choose the candidate with the lowest cost:

`J = (L + k * c) * m`

- `L`: path length from the robot to the viewpoint.
- `c`: distance from the viewpoint to the previous goal (continuity).
- `k`: continuity weight, start at 0.5.
- `m`: camera multiplier. **passage 0.7, unsure or not viewed 1.0, unlikely
  2.5**.

The multiplier is bounded on purpose. An unlikely candidate that is close still
beats a likely one across the house. Strict priority tiers were rejected
because they would recreate P1.

### 6.3 Parking unresolvable candidates

A candidate is **parked** (kept, but not selected) when either:

- the robot reached its viewpoint, the map had time to update, and the cluster
  is substantially unchanged; or
- navigation to it failed twice, from two different viewpoints if available.

Rules:

- A parked candidate **reopens** if its cluster grows or changes shape.
- When only parked candidates remain, each gets one more try from a new
  viewpoint.
- Then the session ends and **reports the parked list** with a reason for each.
- "Done, with these gaps unresolved" and "blocked by navigation" are reported
  as different outcomes.

### 6.4 Camera judge

**When.** On arrival at a goal, robot stopped. Rotate toward at most 3 unjudged
candidates that are in map line of sight and within about 3 m.

**Direction of projection: map to image.** The candidate's known map position is
projected into the image and marked with a vertical band. The model never has
to return coordinates. Only bearing must be accurate, not depth.

**Question.** "Beyond the marked band, does walkable space continue, such as a
doorway, a passage or more room? Or is it a shallow gap, such as under or
behind furniture? Answer passage, unlikely or unsure."

**Not asked:** whether the robot fits. Geometry answers that.

**Judge.** A separate node, so it can be swapped. A vision-language model
first, because it needs no training. A local detector later if it works.

**Timing.** Wait at most about 10 s, then continue with "unsure". A late answer
applies to the next decision.

**Storage.** A verdict is stored with a map position and cluster size. It is
re-matched to current candidates by proximity, and dropped if the cluster has
changed substantially. A closer, more head-on view replaces an older one.

**Replay.** Every image, prompt and answer is logged, so runs can be debugged
and judges compared offline.

### 6.5 Interface and node changes

- Algorithm memory across calls, safe under repeated calls in one tick.
- A goal-result hook: reached, aborted, timed out, no progress.
- Camera verdicts added to the input, as plain data.
- A goal orientation, or a "look at these bearings" output.
- **Goal timeout scaled with path length.** Without this, far candidates will
  always fail.

## 7. Staged build

Depth obstacles (6.0) are worth building whatever happens to the judge, and can
proceed independently. Test them with known low and overhanging objects:
detection rate, false marks on bare floor, and Pi load.

The judge stages are separate, and each must earn the next one.

- **Stage 0, no judge.** Path-length ordering, continuity, parking, scaled
  timeout. This is the baseline the camera must beat.
- **Stage 1, offline judge study.** About 30 candidate openings, real and fake,
  photographed from the robot and hand-labelled. Repeat from a higher
  viewpoint. Main number: **real passages called "unlikely"**. Second: fake
  openings correctly called "unlikely".
- **Stage 2, camera multiplier live.** Only if Stage 1 passes.

Proposed stop rule: abandon the camera if more than 10% of real passages are
called "unlikely", or fewer than half of fake openings are, or Stage 2 does not
cut travel distance by at least 15% against Stage 0.

Proposed metrics per run: distance driven, time, mapped area, failed goals,
parked candidates, rooms entered more than once, and whether any room was
missed.

## 8. Prior art

Read in full text:

- **Bao et al., "Topology-based Visual Active Room Segmentation", ICRA 2025.**
  Door candidates from ray casting on the map, filtered by an RGB door detector
  over 12 views; frontiers within a room; a room graph. Tested in the Habitat
  simulator on Gibson scenes, on a desktop CPU; no real-robot exploration test
  is reported. Exploration: 363 s and 93.7% coverage, against 463 s and 94.6%
  for a basic frontier method. Another frontier method (315 s) and a learned
  one (229 s) were faster. Stated limits: dependence on the door detector, and
  spaces without clear geometric boundaries.
  <https://freeformrobotics.org/wp-content/uploads/2025/04/ICRA2025_Segmentation.pdf>

Known only from search summaries, so **[unverified]**:

- **VLFM:** geometric frontiers ranked by a vision-language model, for finding
  objects. Closest to this design's split. <https://arxiv.org/pdf/2312.03275>
- **NoMaD:** image-based exploration policy with a topological graph.
  <https://arxiv.org/pdf/2310.07896>
- **Comparison of visual navigation models:** reports confusion between
  look-alike places. <https://arxiv.org/html/2603.25937>
- **Antonazzi et al.:** general door detectors fall short from a robot's
  viewpoint; site-specific fine-tuning helps.
  <https://arxiv.org/abs/2203.03959v1>
- **CapNav:** vision-language models often miss that a passage is too tight.
  <https://arxiv.org/pdf/2602.18424>

The search was brief. No work was found matching camera advice for whole-home
mapping from a camera this low; that is not evidence none exists.

## 9. The author's critique

### Is the camera needed at all?

- Stage 0 may fix P1 and P2 by itself. Parking and path-length ordering use no
  images.
- This design is **geometry-led with a small camera term**. It does not deliver
  the camera-driven algorithm that was asked for.
- The multiplier only matters when candidates have comparable path lengths. It
  may rarely change a decision.
- In a small home, every candidate must be resolved eventually. Reordering may
  save little.

### The camera's question may be ill-posed

- **A frontier is not a doorway.** A 360° lidar often sees through a door, so
  the frontier lies deep inside the next room. The band then marks some distant
  point, not an opening.
- The candidate may be hidden from the camera by something the map does not
  show.
- "Does space continue?" may be unanswerable from one still of a dark gap, even
  for a person.
- Stage 1 uses hand-picked openings and may look far better than real frontier
  candidates. It should sample candidates from recorded runs.

### Camera geometry

- At 0.075 m the view is dominated by furniture legs and lower door frames. With
  a 55° vertical view and 5° down tilt, the top of the image reaches only about
  0.9 m high at 2 m distance **[depends on camera model]**.
- For judging openings, the low viewpoint cannot look over furniture, although
  its vertical view does see things the lidar slice misses.
- Rotating to look adds time, and in-place rotation may disturb SLAM
  **[unverified]**.

### Parking

- "Substantially unchanged" needs a threshold that will be wrong in some homes.
- SLAM may update the map only after the robot moves a minimum distance
  **[unverified for these settings]**, so a gap may look unresolved because the
  map is stale.
- A real doorway can be parked after two navigation failures. It is reported,
  but the room is still unmapped.
- Matching parked entries and verdicts across loop closure by proximity is
  weak.

### Completeness

- "No lost candidates" is **not** "no lost rooms". The frontier detector's size
  and clearance filters can hide a real opening before the camera or parking
  ever sees it.
- A closed door looks like wall to the lidar. This design ignores it.

### Cost and compute

- `J` is greedy. It can still oscillate between two similar candidates, and
  `k`, `m` and the 3 m view range have no evidence behind them.
- Grid search in pure Python on a Pi may be slow on a large map
  **[unverified]**.
- Treating unknown space as impassable in the path search may distort path
  lengths on a patchy map.

### Dependencies and risks

- A hosted model sends images of a home to a third party, costs money, answers
  nondeterministically, and needs a network that is already unreliable.
- P2 may be mostly a **navigation** failure (timeout, controller, inflation). No
  goal choice fixes that.
- Depth obstacles reduce P3 only for what is in front of the camera and
  detectable by stereo. A persistent obstacle layer under loop closure is
  unsolved here.
- An offline grid simulator can compare Stage 0 orderings but cannot evaluate
  the camera or Nav2 behaviour.

## 10. Questions for the evaluator

1. Is there a design where the camera drives decisions **and** a missed
   detection cannot lose a room?
2. Should the camera judge something other than frontiers: openings found on the
   map, whole views, or places visited?
3. Is there a better use of this camera than judging candidates?
4. Is the multiplicative cost sound? Would information gain, a tour over all
   candidates, or room-level ordering be better?
5. How should "unresolvable" be decided without losing real passages?
6. How should stored verdicts survive loop closure?
7. Is there an established method that should be adopted instead?
8. Are the Stage 1 test and the stop rule able to disprove the idea? Are 30
   samples enough?
9. What is the smallest version worth building, and what should be cut?
10. Which problem would you diagnose from logs before building any of this?
11. How should camera-only obstacles be stored, cleared and kept aligned with
    the lidar map, and should they affect which candidates exist?
