# I37 Nav2's container crashes or is killed at every stop

**Priority**: not set (the user's call)

**Date Created:** 2026-12-12

## Symptom

Stopping the `nav2` unit never ends cleanly. `nav2_container` either
segfaults (exit code -11) or ignores Ctrl-C until better_launch force-kills
it. Nothing shows on the screen unless you read the log.

**46 of 46 stops on 2026-12-12**, with Nav2 as its own process: 31 segfaults,
15 kills. The old way of starting it stopped badly too. Logs are in
`~/startup_soak/` on the robot (runs listed in I36).

## Why it matters

- **It probably jams ROS on the whole robot.** Twice that day a Fast DDS
  shared-memory lock was left stuck after such a stop, and every new ROS
  program hung until `/dev/shm` was cleared and base restarted. The link is
  likely, not proven.
- Since the I36 fix Nav2 no longer uses shared memory, so it should not be
  able to cause that jam. The bad stop itself remains.

## What was checked

- **It is not the shared-memory transport:** 10 of the 46 stops were without
  it, and they ended the same way.
- **The log of a stop** (`211243`, cycle 2): Ctrl-C reaches the container;
  0.15 s later the lifecycle manager says *"SERVER controller_server IS
  DOWN"*; it then asks servers for transitions they can no longer make; then
  the segfault.

## Latest theory

Unverified. The lifecycle manager runs in the same container as the servers
(F42). All of them shut down at once on Ctrl-C, and the manager reacts to the
first one going by changing the state of others that are being destroyed.

## Ways forward

- **Shut Nav2 down in order first:** ask `lifecycle_manager_navigation` to
  shut its servers down, through its own service, before the container gets
  Ctrl-C. Not tried.
- Get a backtrace from one segfault, and look for it upstream.

**Check:** 10 stops in a row that end with neither a kill nor an exit code.

## Still there with the fixes built, 2026-12-13

30 of 30 stops ended badly: 12 segfaults, 18 kills (run in I36). **No lock was
left stuck**, which fits the idea that Nav2 can't jam ROS once it is off shared
memory.
