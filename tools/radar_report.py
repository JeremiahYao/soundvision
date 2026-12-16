#!/usr/bin/env python3
"""Summarise a rear radar log from `check_hardware.py radar --log FILE`.

    python tools/radar_report.py radar_lid_on.csv
    python tools/radar_report.py radar_lid_on.csv radar_lid_off.csv   # compare

Prints the farthest distance a target was followed, gaps in the reports and in
tracking, and short-lived targets that are probably ghosts.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from soundvision.radarlog import analyse, read_log  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+")
    a = ap.parse_args(argv)
    for f in a.files:
        print(f"\n{f}")
        for line in analyse(read_log(f)).lines():
            print("  " + line)
    return 0


if __name__ == "__main__":
    sys.exit(main())
