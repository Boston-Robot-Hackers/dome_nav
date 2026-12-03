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
