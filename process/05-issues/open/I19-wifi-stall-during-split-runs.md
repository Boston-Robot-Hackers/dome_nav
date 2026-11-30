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
