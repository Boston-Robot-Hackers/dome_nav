#!/usr/bin/env python3
# test_load_log.py — reading /proc's tables for the load logger (I42)
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-12-15
# Updated: 2026-12-15
# Open Source Under MIT license

import importlib.util
from pathlib import Path

TOOL = Path(__file__).parent.parent / "tools" / "load_log.py"
spec = importlib.util.spec_from_file_location("load_log", TOOL)
load_log = importlib.util.module_from_spec(spec)
spec.loader.exec_module(load_log)

UDP_TABLE = """\
   sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode ref pointer drops
  522: 00000000:1CE8 00000000:0000 07 00000000:00034000 00:00000000 00000000  1000        0 77001 2 0000000000000000 655
  523: 00000000:1CE9 00000000:0000 07 00000010:00000000 00:00000000 00000000  1000        0 77002 2 0000000000000000 0
"""


def test_udp_table_gives_waiting_bytes_and_drops_per_socket():
    assert load_log.udp_sockets(UDP_TABLE) == {
        "77001": (0x34000, 655),
        "77002": (0, 0),
    }


def test_cpu_ticks_survive_a_program_name_with_spaces_and_brackets():
    stat = "42 (a (b) c) S " + " ".join(["0"] * 10) + " 120 30 0 0"
    assert load_log.cpu_ticks(stat) == 150


def test_idle_and_waiting_for_disk_do_not_count_as_busy():
    assert load_log.busy_and_total_ticks("cpu  10 0 5 80 4 0 1 0 0 0\n") == (16, 100)
