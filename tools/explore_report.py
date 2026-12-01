#!/usr/bin/env python3
# explore_report.py — print a per-goal report of one exploration session
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-30
# Updated: 2026-11-30
# Open Source Under MIT license
#
# Usage:
#   python3 tools/explore_report.py ~/.dome/telemetry/explore-<date>-<map>.jsonl
#
# Reads the matching .decisions.jsonl beside it when present, for the jump flag.

import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from dome_nav.decision_record import decisions_path, read_decisions
from dome_nav.explore_report import build_report, format_report, read_rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", help="explore-*.jsonl telemetry file")
    args = parser.parse_args()
    decisions_file = decisions_path(args.telemetry)
    records = read_decisions(decisions_file) if os.path.exists(decisions_file) else []
    goals, summary = build_report(read_rows(args.telemetry), records)
    print(format_report(goals, summary))


if __name__ == "__main__":
    main()
