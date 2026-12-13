# I31 The `nav2` unit started on its own often leaves an empty container

**Priority**: Medium

**Date Created:** 2026-12-02

## Symptom

- `bl dome_nav robot.launch.py --unit nav2 --log_level info`, started in a
  real terminal beside a running `dome2` launch, prints *"Starting ROS2
  launch service"* and then nothing. No Nav2 server is loaded.
- **Three hangs in four tries on 2026-12-02** (16:11, 16:33, 16:36). The
  16:16 try, with the same command, loaded all servers within 4 s.
- The explorer then warns *"NavigateToPose server not ready"* for ever.
- Not the I28 case: the launch has a terminal.

## What was checked

- **The container is healthy and idle.** `/nav2_container` is on the graph;
  all its threads are waiting. It has no parameter services by design, and
  its load service is a hidden name, so a plain `ros2 service list` shows
  only `get_type_description`.
- **The launch-service child process is idle too.** better_launch forks it
  (`better_launch/elements/ros2_launch_wrapper.py`, `start`). In the hung
  case its event loop is waiting, and one Python thread is blocked reading
  a pipe, which is where `queue_watcher` waits for a launch description.
- Its log (`<run log dir>/ros2_launch/launch.log`) has the three start-up
  lines and no *"Loaded node"* line.
- `--log_level info` is not the trigger: the try that worked used it.
- Not checked: the parent process, where the include is put on the queue.
  Tracing it needs `sudo`.

## Latest theory

The Nav2 include never reaches the forked launch service. In
`BetterLaunch.include` the service is started (a fork of a process that
already has threads and a DDS participant) and the include is queued
straight afterwards. A race between the two is suspected. In a `dome2`
launch the service is already running for the drivers when Nav2 is
queued, which would explain why the single launch has not shown this.
**Not verified.**

## Workaround

Start Nav2 through `dome2` (`--options "d sl n e ..."`). That gives up
`--log_level`, which `dome2` does not pass on.

## Triage (2026-12-12): do now, before the next robot drive

It hung again on one of two starts on 2026-12-12. The F37 and F54 drives both
start `nav2` on its own.

**Narrowed by reading the code, not yet verified:**

- ROS's `LaunchService.include_launch_description` queues an include safely
  whether or not its loop is running, so a late include is not lost there.
- The child's `queue_watcher` was still blocked reading its pipe. So the
  include probably never left the parent, whose `multiprocessing.Queue`
  sends from a background thread.

**Plan:**

1. Find the cause, about an hour at most: start and stop the unit repeatedly
   with the robot still, and log whether the parent sends the include. A
   fault in better_launch is reported upstream.
2. If no cause turns up, have `start_nav2` run `ros2 launch nav2_bringup` as
   its own process. Check that Ctrl-C still stops everything.

Check: about 10 starts in a row load the servers. Add a test where feasible.

**Workaround with the unit still running:** the command in
`process/04-tasks/results/TF54-results.md`, *Nav2 started alone (I31)*.

## Findings 2026-12-12

- **A harmless include never hung:** 55 starts of an empty container plus a
  one-line ROS 2 launch file, on the robot, on a separate ROS domain. So the
  hand-over alone, under light load, does not show the fault.
- `dome2/tools/startup_trace.py` logs each step of the include's way to the
  launch service, and dumps both processes' stacks on a hang. It also has the
  fallback (Nav2 as its own `ros2 launch` process). `start_nav2` is unchanged.

Next: the robot session (run sheet in dome2).

## Caught in the act, 2026-12-12 (17:04, robot still)

Cycle 3 of 7 hung with an empty container
(`~/startup_soak/20261212-165947-nav/03_nav2.trace`).

- **The include did arrive:** queued, then received by the launch service
  14 ms later. The *Latest theory* above is wrong.
- **Where it stopped:** 40 s later the forked launch service was still inside
  rclpy's `create_service`, called from `create_node`, called from launch_ros's
  `LoadComposableNodes`. That is the first ROS node the fork creates.
- **Probable cause, not proven:** the fork copies a process that already runs
  ROS threads. If one held a lock at that moment, the copy can never get it.
  better_launch's source says it needs `fork` for now.
- This fits the 55 clean starts: they loaded no component, so the fork
  never made a ROS node.

**Workaround to prove next:** Nav2 as its own `ros2 launch` process, which
does not fork. It is part 2 of the run sheet in dome2. `start_nav2` is still
unchanged.

**The run's other results don't count.** Nav2 was never active in any cycle
because base was unhealthy: no messages on `/scan`, though `/scan/unfiltered`
had them at 10 Hz. A Fast DDS shared-memory lock was also stuck by the end,
so every new ROS program hung. Clearing `/dev/shm/fastdds_*` and restarting
base fixed both; why base was unhealthy is unknown.

## The workaround held, 2026-12-12 evening

With Nav2's launch file as its own `ros2 launch` process, all 11 parts loaded
in **46 of 46 starts** (four runs, listed in I36). The old way hung in 1 of 7
the same day.

## Fix written 2026-12-12, not committed

`launch_units.py`: `slam` and `nav2` now start the upstream launch file as a
`ros2 launch` process, and everything they start runs with
`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`. Tests cover both.

**One difference from the test runs:** there the `better_launch` launcher was
off shared memory too. A unit can't set that for its own launcher.

Left: build, then 30 starts of the real launch files on the robot.

## The fix held, 2026-12-13

Built, then 30 starts of the real launch files: all 11 parts loaded in **30 of
30** (run and times in I36). With the runs of 2026-12-12 that is 76 of 76.

Left: commit and close.

**Closed 2026-12-13.** Fixed and checked on the robot.
