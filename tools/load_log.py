#!/usr/bin/env python3
# load_log.py — record each ROS node's CPU and dropped packets once a second (I42)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-15
# Updated: 2026-12-15
# Open Source Under MIT license
"""Say which came first when Nav2 falls behind: dropped packets or a full CPU.

    python3 tools/load_log.py <run name>      (Ctrl-C to stop)

Writes ~/.dome/telemetry/load-<date>-<run name>.jsonl, one row a second:

- `load_1m`, `cpu_busy_pct`: the whole Pi; 100 is all four cores.
- `nodes`: per node, `cpu_pct` (100 is one core), `dropped` (packets the kernel has
  thrown away because the node's receive buffer was full, since the node started) and
  `queued_kb` (what waits in its fullest buffer now; the limit is
  net.core.rmem_default).

It reads /proc only and joins no ROS graph, so it adds next to no load. Its clock is
the system's, the same as the bag's and the telemetry's.
"""

import json
import os
import re
import sys
import time
from datetime import datetime
from pathlib import Path

PROC = Path("/proc")
PERIOD_S = 1.0
# Finding which node owns which socket is the costly part, and it rarely changes.
NODE_SCAN_EVERY = 10
NODE_NAME = re.compile(r"__node:=([\w/]+)")
SOCKET_LINK = re.compile(r"socket:\[(\d+)\]")


def udp_sockets(table: str) -> dict[str, tuple[int, int]]:
    """Socket inode -> (bytes waiting, packets dropped) from /proc/net/udp's text."""
    sockets = {}
    for line in table.splitlines()[1:]:
        fields = line.split()
        queued_bytes = int(fields[4].split(":")[1], 16)
        sockets[fields[9]] = (queued_bytes, int(fields[-1]))
    return sockets


def cpu_ticks(stat: str) -> int:
    """User plus system ticks from /proc/<pid>/stat's text."""
    # The program name is in brackets and may hold spaces.
    fields = stat.rpartition(")")[2].split()
    return int(fields[11]) + int(fields[12])


def busy_and_total_ticks(stat: str) -> tuple[int, int]:
    """Whole-machine ticks from /proc/stat's first line; idle and iowait are free."""
    ticks = [int(field) for field in stat.splitlines()[0].split()[1:9]]
    total = sum(ticks)
    return total - ticks[3] - ticks[4], total


def find_nodes() -> dict[int, tuple[str, set[str]]]:
    """pid -> (node name, its socket inodes) for every running ROS node."""
    nodes = {}
    for folder in PROC.glob("[0-9]*"):
        try:
            match = NODE_NAME.search(
                (folder / "cmdline").read_text().replace("\0", " ")
            )
            if match is None:
                continue
            links = [os.readlink(link) for link in (folder / "fd").iterdir()]
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue  # it ended meanwhile, or belongs to another user
        inodes = {found[1] for link in links if (found := SOCKET_LINK.match(link))}
        nodes[int(folder.name)] = (match[1], inodes)
    return nodes


class LoadSampler:
    """Turns /proc's running totals into rates, one sample after another."""

    def __init__(self):
        self.ticks_per_s = os.sysconf("SC_CLK_TCK")
        self.last_ticks: dict[int, int] = {}
        self.last_time_s = time.monotonic()
        self.last_machine = busy_and_total_ticks((PROC / "stat").read_text())

    def sample(self, nodes: dict[int, tuple[str, set[str]]]) -> dict:
        now_s = time.monotonic()
        elapsed_s = now_s - self.last_time_s
        self.last_time_s = now_s
        sockets = udp_sockets((PROC / "net/udp").read_text())
        rows = {}
        for pid, (name, inodes) in nodes.items():
            try:
                ticks = cpu_ticks((PROC / str(pid) / "stat").read_text())
            except (FileNotFoundError, ProcessLookupError):
                continue  # ended since the last scan
            used = ticks - self.last_ticks.get(pid, ticks)
            self.last_ticks[pid] = ticks
            own = [sockets[inode] for inode in inodes if inode in sockets]
            rows[name] = {
                "cpu_pct": round(100 * used / self.ticks_per_s / elapsed_s),
                "dropped": sum(dropped for _, dropped in own),
                "queued_kb": round(
                    max((queued for queued, _ in own), default=0) / 1024
                ),
            }
        busy, total = busy_and_total_ticks((PROC / "stat").read_text())
        last_busy, last_total = self.last_machine
        self.last_machine = (busy, total)
        return {
            "stamp": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "load_1m": os.getloadavg()[0],
            "cpu_busy_pct": round(
                100 * (busy - last_busy) / max(1, total - last_total)
            ),
            "nodes": rows,
        }


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: load_log.py <run name>")
    home = Path(os.environ.get("DOME_HOME", Path.home() / ".dome"))
    date = datetime.now().astimezone().date()
    path = home / "telemetry" / f"load-{date}-{sys.argv[1]}.jsonl"
    print(f"Writing {path}. Ctrl-C to stop.")
    sampler = LoadSampler()
    count = 0
    with path.open("a", buffering=1) as log:
        try:
            while True:
                time.sleep(PERIOD_S)
                if count % NODE_SCAN_EVERY == 0:
                    nodes = find_nodes()
                log.write(json.dumps(sampler.sample(nodes)) + "\n")
                count += 1
        except KeyboardInterrupt:
            print(f"{count} rows written.")


if __name__ == "__main__":
    main()
