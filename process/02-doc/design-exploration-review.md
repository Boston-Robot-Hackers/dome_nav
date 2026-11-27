# Review of the two exploration design proposals

Date: 2026-11-27

## Scope and method

This reviews `design-room-exploration.md` and `design-camera-exploration.md`.

Two reviewer agents, `room` and `camera`, each reviewed the code independently, then each challenged the other's report once. The reports were relayed in condensed form. `camera` did not answer `room`'s final objections.

Nothing was run, no logs were analysed, and nothing was measured on the robot.

## Verdict

**Don't build either design as written.** Check the robot logs first, then build a small baseline that takes what the two designs have in common.

The camera design is better grounded: it uses path length, drops the minimum goal distance, scales the timeout with distance, and parks doubtful gaps with a way to reopen them.

## Findings

*Confirmed* means the main session re-read the cited file. *Reported* means only a reviewer checked it.

### 1. The documents describe parameters the robot does not use

Both cite a 1.3 m minimum goal distance, a 1.0 m preferred distance and 15-cell clusters. Those are the dataclass defaults in `dome_nav/frontier_params.py`.

The robot runs 0.5 m, 2.0 m, cluster size 10 and an inward buffer of 0 (`EXPLORER_PARAMS` in `dome_nav/launch_units.py`). *Confirmed.*

- The explanation that 1.3 m excludes nearby gaps does not apply to robot runs.
- Better suspects, both unverified: straight-line scoring toward the preferred distance, which can pick a frontier through a wall (`frontier_explorer.py`, `score_distance_to_preferred`), and goals placed at the edge of unknown space because the buffer is 0.

### 2. Sensor heights are relative to `base_link`, not the floor

`base_link` is 0.07 m above the footprint. The lidar is therefore about 0.175 m above the floor and the camera about 0.145 m (`dome2/config/dome3.urdf`, `config/dome3_sim.urdf`). *Confirmed in the URDF; not measured on the robot.*

- A comment in `config/dome3_sim.urdf` gives a different hardware laser position, `-0.15 0 0.1` from `base_link`.
- The camera sits below the lidar plane, so it cannot see over anything that blocks the lidar.
- The band the lidar cannot see is wider than the documents and F37 assume.
- The field-of-view arithmetic in section 9 of the camera design needs redoing.

### 3. Closing a gap because it was "seen" is unsafe

- `map_update_interval` is 10 s. *Confirmed.*
- A scan is added only after 0.5 m or 0.5 rad of movement. *Confirmed.*
- `xy_goal_tolerance` is 0.5 m, so a "reached" goal can be about 0.8 m from its frontier. *Tolerance confirmed.*
- The next goal is picked on the next 1 Hz tick. *Reported.*

Any rule that closes or parks a gap needs a map stamp newer than arrival with a scan integrated after arrival, the actual robot pose, and a way to reopen the gap when its cluster changes.

### 4. The camera judge is aimed at the wrong problem

It only looks at candidates within 3 m and in map line of sight. The lidar reaches 10 m (*confirmed*), so these are gaps the lidar already failed to resolve.

- At best it can label stubborn corners. Its verdict should feed parking, never goal ordering.
- The proposed 30 samples cannot support a 10% miss threshold. About 100 real passages are needed, drawn from parked candidates in recorded runs.
- No vision-language model backend was found in the sibling packages. *Reported.*
- A hosted model would depend on the wifi link that I19 shows is already under strain.

### 5. A persistent global depth layer risks reintroducing I17

The global costmap's obstacle layer was removed (*confirmed*). Persistent depth marks could trap a stopped robot, and loop closure would make them drift.

F37 should stay local-costmap only. This will not remove all wedging, because the global planner still cannot see camera-only obstacles.

### 6. Existing deferred work is not cited

F28 (reason-tagged goal exclusion) and F30 (path-distance ranking) cover much of the low-risk work. A permanent closed-gap set would add a third exclusion list beside the blacklist and the per-tick rejected set.

### 7. The goal interface is underspecified

- The node rejects candidates after the algorithm picks them, and returns rejections only as extra blacklist points. *Reported.*
- A stateful algorithm needs to be told which goal was dispatched and how it ended, with a reason.
- Goals are always sent at yaw 0, so arrival headings and any arrival images are arbitrary. *Reported.*

### 8. Failure handling differs from the description

Only no-progress and "start occupied" failures count toward the stuck stop. Timeouts and aborts do not, so repeated bad goals can go on longer than both documents assume. *Reported; both reviewers checked it.*

The 25 s timeout is fixed and runs only while a goal is active. *Confirmed.* Time spent looking between goals is not timed out, but it still costs wall-clock time.

### 9. The room model is the weakest part

With a 10 m lidar, one stop in the middle of a room reveals most of it, so driving the perimeter gains little. Segmenting rooms on a partial map is the highest-risk piece. *Judgment.*

### 10. Testing

An offline simulator will flatter gap closure and parking unless it models map refresh delay, minimum travel before a scan, goal tolerance, timeouts and phantom cells.

Every comparison should include wall-clock time, not only distance.

## Changes to the proposals' ideas

- **Continuity term (camera design §6.2):** drop it as written. After a reached goal it mostly repeats the distance term, and after a failed goal it pulls the robot back toward the failure. Base it on direction of travel.
- **Camera judge:** no live judge. Save one image per arrival to the robot's disk, then decide from the data.

## Recommended order

1. **Logs, no code.** For each failed goal in the 2026-11-23 runs, record the reason, the distance at timeout and whether it revisited an earlier area.
2. **Interface.** Report dispatch and result to the algorithm, scale the timeout with path length, and allow a goal heading.
3. **Baseline.** F30, F28, travel-direction continuity and parking with the freshness guard. Parked gaps get a final retry and are always reported. Compare time, distance, failed goals and repeat visits with today's algorithm.
4. **Low obstacles.** F37 in the local costmap only, after measuring sensor heights on the robot. It can run alongside step 3. Its test should count no-progress failures near camera-only obstacles.
5. **Optional.** An offline study of the camera judge.

**Not to be built:** room segmentation, perimeter and interior phases, a global depth layer, or any camera influence on goal ordering.

## Open decisions

- Whether camera-led exploration is postponed behind the baseline.
- Whether to revive F28 and F30 or file new features.
- Whether the robot may save images, and whether a hosted model may ever receive images of the home.
