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
