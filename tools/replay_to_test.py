#!/usr/bin/env python3
"""Turn a recorded walk that went wrong into a test.

    python tools/replay_to_test.py recordings/2026-12-16_101500 kerb_missed \\
        --from 40 --to 55 --say "stop" --not-say "path clear" --note "kerb at 52 s, no warning"

Copies that part of the recording (from 3 s earlier for the sensors) into
tests/replays/kerb_missed/ with an expect.yaml. tests/test_replays.py then
replays every folder there and checks what is said. It fails until the bug is
fixed, so fix it in the same branch.

The video is left out unless --keep-video is given: the replay only needs the
recorded boxes, tilt and sensor readings, and a test in the repository must
not show people. (Without the video, image checks - traffic light colour,
steps, zebra crossings, view blocked - do not run in the replay.) If you keep
the video, check that nobody can be recognised in it first.

To see what is said now:  python -m soundvision --replay tests/replays/kerb_missed
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main(argv=None) -> int:
    import yaml

    from soundvision.recording import copy_recording
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording")
    ap.add_argument("name", help="folder name under tests/replays")
    ap.add_argument("--from", dest="start", type=float, default=0.0, help="seconds into the recording")
    ap.add_argument("--to", dest="end", type=float, default=None)
    ap.add_argument("--say", action="append", default=[], help="must be said (part of the words)")
    ap.add_argument("--not-say", action="append", default=[], help="must not be said")
    ap.add_argument("--note", default="", help="what went wrong, in a sentence")
    ap.add_argument("--keep-video", action="store_true")
    ap.add_argument("--into", default=str(ROOT / "tests" / "replays"))
    a = ap.parse_args(argv)
    if not a.say and not a.not_say:
        ap.error("give at least one --say or --not-say")
    dst = Path(a.into) / a.name
    if dst.exists():
        ap.error(f"{dst} already exists")
    copy_recording(a.recording, dst, a.start, a.end, keep_video=a.keep_video)
    expect = {"note": a.note, "say": a.say, "not_say": a.not_say}
    with open(dst / "expect.yaml", "w", encoding="utf-8") as f:
        yaml.safe_dump(expect, f, sort_keys=False)
    print(f"made {dst}; run: python -m pytest -q tests/test_replays.py")
    return 0


if __name__ == "__main__":
    sys.exit(main())
