# TF53 results — validate the real robot on the second floor (F53)

> **Renumbered 2026-12-10: this was F52.** The VM filed its own F52 (*faster on
> long goals*) the same week and pushed first, so this one, still unpushed on
> the robot, became F53. `TF52.N` in earlier notes about the second floor means
> `TF53.N` here.

Results of each step, under the step's heading. The task file keeps the
descriptions.

## TF53.0 — Agree the criteria and the open questions

**F53 approved as written, 2026-12-09**, then **trimmed the same day** to one
explore run on `up1`. Teleop map `up1t`, run 2 `up2`, the hand sketch, the
resume test and the rooms-and-doors scoring were dropped.

**Placement (2026-12-09): robot + VM.** The robot runs
`bl dome2 explore.launch.py --map_name <name> --explorer False`; the VM runs
`bl dome2 station.launch.py --explorer True --map_name <name>`.

**Doors:** left as they are on the day; no advance plan. **Depth recording
(F51 TF51.1):** not in this session.

## TF53.1 — Prepare the floor

**Stairs blocked: yes** (user, 2026-12-09). Open doors: not yet noted.

## TF53.2 — Preflight

**Robot side, 2026-12-09:**

| Check | Result |
|---|---|
| Robot address (`hostname -I`) | `192.168.4.100` |
| `dome_nav` commit | `cf206bd`, level with `origin/main`; only the F53 files uncommitted |
| `dome2` commit | `a5b6a50`, level with `origin/main`, clean |
| Installed copy | was stale; rebuilt, and three modules compared equal to source |
| Stale nodes | none: only `base.launch.py --bluetooth False` and its nodes, no slam, Nav2 or explorer |
| `/scan` | 10.0 Hz |
| Battery | 79%, 11.58 V, not undervoltage |
| Map names | no `up1t`, `up1` or `up2` in `~/.dome/slam_maps/` |
| Bag names | no `up*` in `~/bags` |
| Disk | 31 GB free |
| ROS network settings | `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`; `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` unset |

**Discovery check from the robot, 2026-12-09:** with the user's station
running on the new VM, `ros2 node list --no-daemon --spin-time 10` on the
robot lists only the robot's own 14 nodes. **The robot does not see the
VM.** The robot is on `192.168.4.100/22`; the robot's firewall is off. Which
host is the VM is not known from the robot side.

**Fix, 2026-12-09:** the VM had a second adapter (`172.16.173.x`, VMware's
own network) beside the bridged one (`192.168.4.23`). The robot pinged the
VM but heard no multicast from it. With the second adapter removed,
`ros2 multicast send` on the VM reached the robot. VM's ROS settings match
the robot's (`SUBNET`, domain and RMW unset).

**Discovery confirmed, 2026-12-09:** with the station started after the
adapter fix, the robot lists the VM's `/explore_manager` and
`/pad_buttons`.

**Station start on the new VM:** two nodes die at import, missing Python
modules on the new VM: `dome_viz_bridge` (`aiohttp`) and `llm_node`
(`anthropic`). Neither is part of dome_nav; the map page is the one F53
would use.

**Not done:**

- The new VM: its address, its three ROS network settings, its build.
- The reach check from the farthest room.
- `dome_pad` and `dome_telemetry` are each one commit ahead of their
  remotes (a kit sync); it does not affect the run.

**VM daemon, 2026-12-09:** on the VM, plain `ros2 node list` printed
nothing; `--no-daemon --spin-time 10` listed the robot's nodes (slow only
because of the 10 s spin). After `ros2 daemon stop` / `ros2 daemon start`,
plain `ros2 node list` works and is fast. Likely cause: the daemon was
started before the second adapter was removed (unverified).

**Reach, 2026-12-09:** `ros2 topic hz /scan` on the VM: 10 Hz. Robot's
room for this check: not recorded.
