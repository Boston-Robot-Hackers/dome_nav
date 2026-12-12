# I19 Pi unreachable for minutes during robot + VM runs (suspected wifi packet load)

**Priority**: Low (lowered 2026-11-24; parked, not being worked).

## Symptom

2026-11-23, around 19:30–19:40, during the `n2302`–`n2305` robot + VM runs:
for several minutes the Pi answered nothing — shell (SSH) and VS Code remote
both reported no connection. Then it recovered on its own.

## What was checked

- **Not a crash:** uptime continuous since 2026-11-22 15:33; `sysstat`
  logged on schedule at 19:30 and 19:40.
- **Not power or heat:** `vcgencmd get_throttled` = `0x0`.
- **Not memory:** ~13.7 GB available, no swap, no OOM.
- **No wifi carrier loss** after 11:28 (systemd-networkd), no `brcmfmac`
  errors in the window, `wlan0` error counters 0, power-save off.
- **CPU load high:** 10-min load avg 9.4 on 4 cores, CPU ~46 % busy (system
  14.5 %, up from ~4 %); 1-min load 19.6 at 19:42 after the 4th relaunch in
  20 minutes.
- **wifi packet rate quadrupled** (`sar -n DEV`, 10-min averages):

  | window | rx/tx pkt/s | rx/tx kB/s |
  |---|---|---|
  | 19:00–19:10 idle | 251 / 126 | 26 / 21 |
  | 19:20–19:30 | 560 / 575 | 120 / 229 |
  | **19:30–19:40** | **2,340 / 2,095** | **384 / 418** |

- The old SSH session died (reaped 19:42:29); reconnects at 19:39 and 19:42.

## Theory (unverified)

DDS traffic between robot and VM — many small packets — saturates the Pi's
wifi packet budget and CPU (softirq), so SSH/VS Code packets starve. The
split setup sends whole grids across wifi: the explorer's standing
subscriptions to `/map`, `/global_costmap/costmap`, `/local_costmap/costmap`
(reliable QoS, fragmented), plus `/tf`, and dome_viz (`/scan`, `/odom`,
`/map`) if running. `sar` keeps only 10-min averages, so bursts and
per-topic shares are unknown.

## Test plan (next session)

With the stack up (`d sl n p` on the robot, `e` on the VM), **before**
sending the goal, then again while exploring:

```bash
# robot — live wifi packet rate, 1 s samples
sar -n DEV 1 | grep wlan0
# either machine — bandwidth per topic (each ~10 s, Ctrl-C)
ros2 topic bw /local_costmap/costmap
ros2 topic bw /global_costmap/costmap
ros2 topic bw /map
ros2 topic bw /tf
ros2 topic bw /scan
# robot — CPU split incl. softirq
mpstat 1 5
```

Compare: explorer on the VM vs. explorer on the robot (`d sl n e`, nothing
remote). Then pick a mitigation: lower costmap publish rates, explorer
fetching grids only when choosing a goal, explorer on the robot, or Zenoh.

## Second incident, 2026-11-30 (~17:18–17:27)

The Pi lost internet access, with no link loss logged. It stayed reachable
over SSH, so this differs from 11-23 — see *User observation* below.

- **No carrier loss:** `wlan0` stayed associated from 14:05:12 until a manual
  `sudo shutdown now -r` at 17:27:09. `get_throttled` = `0x0` (read after the
  reboot).
- **Load:** 1-min load avg 2.7 at 17:10, 11.9 at 17:20; CPU ~50 % busy.
- **wifi packet rate** 17:10–17:20: 880 rx / 950 tx pkt/s — under half the
  11-23 peak. The 17:20–17:30 `sar` sample was lost to the reboot.
- **Bluetooth gamepad ("Yellow Pad") connected at 17:18:03.** The user
  reports the drop came *close to* turning the gamepad on.

## Second suspect: Bluetooth coexistence (unverified)

wifi and Bluetooth share one combo chip (BCM4345/6), so gamepad traffic can
take radio time from wifi.

- **For:** the 11-30 timing above. On 11-23 the gamepad connected at 10:27:09
  and `wlan0` lost carrier at 10:28:23, then again at 10:38, 11:04, 11:16 and
  11:28 (`reason=4`). It also connected at 16:37:48, before the 19:30 stall;
  no disconnect was looked for.
- **Against:** 11 gamepad connections on 11-22 with no carrier loss logged,
  and the gamepad auto-reconnects at boot (17:27:45 on 11-30) with wifi
  working at idle.
- **Reading:** if Bluetooth matters, it is in combination with load or DDS
  traffic, not alone.

## Added to the test plan

Run the same stack twice, gamepad off and gamepad on, and compare the
`sar -n DEV 1` trace and SSH responsiveness. If the gamepad is the trigger,
options are a USB Bluetooth dongle, a USB wifi adapter, or a wired/2.4 GHz
dongle gamepad.

## User observation, 11-30 incident

During the outage the user killed all ROS processes (`killros -f`) and a
plain `ping` still printed nothing. All of it was typed on the Pi over SSH.

- **The pings were to internet hostnames:** `ping salas.com` and
  `ping google.com` (`~/.bash_history`). A ping by name prints nothing while
  the DNS lookup hangs.
- **The LAN link was working throughout:** SSH session 18 from 192.168.4.21
  ran from 16:53:24 to the reboot with no reconnect, and carried the kill,
  ping and `shutdown` commands.
- **So this incident is not the I19 symptom.** On 11-23 SSH itself died. On
  11-30 the Pi could not reach the internet or resolve names, while the LAN
  stayed up. That rules out a dead radio for 11-30, and makes Bluetooth
  coexistence unlikely for it.
- **Not known:** whether the failure was DNS only or all internet traffic,
  and whether other devices on the network lost internet too. DNS servers
  are the router, `192.168.4.1` and `fdb7:7ac:6f0f:1::1`.

Next time, before rebooting, run `ping -c 3 192.168.4.1`,
`ping -c 3 8.8.8.8` and `resolvectl query google.com` to separate LAN,
internet and DNS.

## Measured cause of the overload, 2026-11-30 17:36–17:42 (`f41demo2` run)

Captured live with `sar`, `tcpdump` and `ss` while the robot stack was up.

- **The Pi was saturated:** load average 19 → 40, CPU 0 % idle, about 46 %
  of it system time and 8–10 % softirq.
- **Loopback carried 127,000–263,000 packets/s.** 88 % of a 40,000-packet
  sample were 112-byte UDP packets to the even ports 7410–7450, which are
  the DDS *discovery* ports, not topic data.
- **The senders are the Nav2 servers:** planner, smoother, waypoint
  follower, route server, controller. About 22 processes each run their own
  DDS participant; middleware is Fast DDS (`librmw_fastrtps_cpp`).
- **wifi carried it too while a remote peer was present:** `wlan0` sent
  17,000–19,000 packets/s (about 3 MB/s) with a remote `/dome_viz_bridge`
  visible. Minutes later, with wifi down to 25 packets/s, the loopback storm
  and the load were unchanged — so the remote peer is not the cause.
- **Effect:** `ros2 topic hz` could not measure most topics, `/tf` ran at
  9 Hz, and `ExploreArea` feedback was all zeros.

**Reading (unverified):** a discovery retransmission storm between the
per-process Nav2 nodes, self-sustaining once the CPU is saturated. The wifi
share of it is a plausible cause of both the 11-23 stall and the 11-30
internet loss.

**Candidate fixes, none tried:** run the Nav2 servers composed in one
process; `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` when nothing runs
off-robot; another middleware (only Fast DDS is installed).

## After the power cycle, 2026-11-30 17:46-17:51 (`f41demo3` run)

Same stack (`d sl n e`), same launch, one 179 s exploration. Logged every
5 s with `sar`.

- **No sustained storm.** Loopback sat at 400-700 packets/s; CPU was about
  54 % idle before the goal started.
- **Short bursts did occur:** 10,000-21,500 packets/s on loopback at 17:47:42,
  17:48:22, 17:48:42 and 17:49:07-17:49:27. Each died out within 5-20 s.
- **Load average** peaked at 13.9 (17:49:12) and fell to 5 by the end.
- **`wlan0`** sent 1,000-3,800 packets/s from 17:48:42 to 17:49:17, then
  returned to about 300. Cause not identified.
- **The bursts hurt navigation:** at 17:48:44 and 17:49:15 the BT navigator
  logged action-ACK timeouts, the planner loop ran at 1 Hz, and the planner
  failed once with *"Costmap timed out waiting for update"*.

**Reading (unverified):** the stack sits near the edge. The same discovery
traffic starts in bursts and normally dies out; on the `f41demo2` run it did
not. What tipped it over is still unknown.

## Closed (2026-12-12, user)

- **The measured overload has not come back at that scale.** It was 127,000
  to 263,000 loopback packets/s on 2026-11-30; Nav2 has run in one process
  since (F42). In `sar`'s 10-minute averages for 12-04 to 12-12 the worst is
  about 7,000 packets/s, on the evening of 12-06, when I33 also recorded many
  EKF delays and dropped scans. Shorter bursts don't show in those averages.
- **Not proven cured,** and the Bluetooth suspect was never tested.
- **The stall of 2026-12-11 (16:52 to 16:57) is unexplained.** Traffic was low
  at 16:50; the reboot lost the sample covering the stall. From 17:04 to 17:53
  `~/wifi.log` shows one lost ping in about 2,900 and a steady signal.

**If the Pi or its nodes freeze again,** file a new issue, with one-second
`sar -n DEV` and `sar -u` logs if possible.
