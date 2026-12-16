"""Every folder in tests/replays is a recorded walk (made with
`python -m soundvision --record`, cut with tools/replay_to_test.py) plus an
expect.yaml saying what must and must not be said. Replay each one."""
from pathlib import Path

import pytest

from soundvision.config import load_config
from soundvision.recording import Replay, load_expect

FOLDERS = sorted(p for p in (Path(__file__).parent / "replays").iterdir() if (p / "expect.yaml").exists())


@pytest.mark.parametrize("folder", FOLDERS, ids=[p.name for p in FOLDERS])
def test_replay(folder):
    for config in (None, Path(__file__).resolve().parents[1] / "config.yaml"):
        rp = Replay(folder, load_config(config)).run()
        rp.close()
        ok, missing, present = rp.check(load_expect(folder))
        assert ok, f"{folder.name} ({config or 'defaults'}): not said {missing}, said {present}; heard {rp.spoken()}"
