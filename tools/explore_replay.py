#!/usr/bin/env python3
# explore_replay.py — replay recorded goal decisions through alternative scorers
# Author: Pito Salas and Claude Code
# Version: 1
# Created: 2026-11-30
# Updated: 2026-11-30
# Open Source Under MIT license
#
# Usage:
#   python3 tools/explore_replay.py ~/.dome/telemetry/explore-<date>-<map>.decisions.jsonl

import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from dome_nav.decision_record import read_decisions
from dome_nav.decision_replay import format_replay, replay_all


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("decisions", help="explore-*.decisions.jsonl file")
    args = parser.parse_args()
    print(format_replay(replay_all(read_decisions(args.decisions))))


if __name__ == "__main__":
    main()
