# I30 The map save at shutdown does not land when a launch stops

## Symptom

Stopping the dome2 launch does not save the map, although F44 made
`slam_manager_node` save on SIGINT. Run `f45run1`, 2026-12-02:

- last `map_saved` event 12:41:29; the launch was stopped at 12:47:50;
- the map files kept the 12:41:29 time;
- no error and no `map_save_failed` event in the log.

**Low priority:** the save at session end works (seen in the same run), so
an explored map is on disk. What is lost is anything mapped after the last
session end, such as teleop mapping.

## Tests done

Read from the launch log only:

- 12:47:50 SIGINT sent to `async_slam_toolbox_node`;
- 12:47:53 SIGINT sent to `slam_manager`;
- 12:47:56 `slam_manager` terminated.

On an isolated domain with a stand-in for `slam_toolbox` that stays up, the
shutdown save works (TF44.0).

## Latest theory

The launcher stops `slam_toolbox` three seconds before `slam_manager`, so
the service the save needs is gone. The three seconds before
`slam_manager` exits fit its wait for that service. Not confirmed: the
node logged nothing either way, which is itself a gap.

Possible fixes, none chosen: stop `slam_manager` first in the launch;
have the launcher call `/dome_nav/save_map` before stopping; or log a
clear warning when the shutdown save cannot be made.

## Also seen, unexplained

Eight `map_saved` events between 12:40:57 and 12:41:29, with no exploration
session running. Something called `/dome_nav/save_map`, or published
`/map` in a way that triggers a save. Not investigated.

## Update 2026-12-02: the node was force-killed

The owner's console output for the same shutdown shows more than the log
search did:

- *"Process 109549 failed to shutdown in time, force killing"*, then exit
  code -9, three seconds after the SIGINT.
- So `slam_manager` was **waiting** (up to 5 s for the `serialize_map`
  service) when the launcher's patience ran out. That is why it logged
  nothing. Before F44 it exited at once, so **the hang came in with F44**.

**Fixed, as a chore with tests:** at shutdown the node no longer waits for
the service. If `slam_toolbox` is gone it logs `map_save_failed` and exits;
if it is there, the save gets 2 s.

**Still open:** the save itself still does not land under the dome2
launch, because of the stop order. The fixes listed above stand.

Also in that output, not part of this issue: `nav2_container` exited with
code -11 (a crash while stopping) after lifecycle errors from
`controller_server`, `bt_navigator` and `behavior_server`.

## Closed (2026-12-12): absorbed into F55

- **The hang fix is confirmed live:** the robot's logs since 2026-12-04 show
  *"slam_toolbox already stopped; no save at shutdown"* on at least 12 maps,
  so the node reports the failure instead of being force-killed first.
- **The save still does not land.** F55 saves regularly while the map
  changes, which does not depend on the stop order.
- The eight unexplained `map_saved` events were never investigated.
