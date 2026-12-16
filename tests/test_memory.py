"""What happens when the 1 GB Pi runs short of memory, with a faked reading:
extras go first, obstacle warnings keep going, and it is said out loud."""
import copy

import numpy as np
import pytest

from soundvision.config import Config, load_config
from soundvision.monitors import Monitors, memory_level
from soundvision.sim import scenarios
from soundvision.simsession import SimSession


def test_memory_levels():
    assert [memory_level(m, 60.0) for m in (None, 500, 119, 59, 29)] == [0, 0, 1, 2, 3]


def test_low_memory_is_spoken_with_what_still_works():
    cfg = Config()
    m = Monitors(cfg.monitors, cfg.mount, 0.0, read_hw=False)
    m.mem_mb = 100.0
    st = m.update(1.0, None, None)
    assert st.memory_level == 1 and not any(e.key == "memory" for e in st.events)
    m.mem_mb = 50.0
    st = m.update(2.0, None, None)
    assert st.memory_level == 2
    assert [e.fragments for e in st.events if e.key == "memory"] == [["memory low", "obstacle warnings only"]]


def _run_with_memory(mode, plan):
    """Walk toward a person while free memory follows `plan` [(from time, MB)]."""
    cfg = load_config(None, {"depth": {"mode": mode}, "modules": {"light_zoom": True}})
    sc = copy.deepcopy(scenarios()["approach_person"])
    sc.pitch_deg = cfg.mount.nominal_pitch_deg
    s = SimSession(sc, cfg, seed=1)
    seen = []

    def each(world, pipe, frame, res, audio):
        mb = [v for t, v in plan if world.t >= t][-1]
        pipe.monitors.mem_mb = mb            # what /proc/meminfo would say next
        seen.append((world.t, pipe.memory_level, list(pipe.dropped)))
    s.run(each)
    return s, seen


@pytest.mark.parametrize("mode", ["geometry", "hailo"])
def test_extras_dropped_first_obstacle_warnings_last(mode):
    s, seen = _run_with_memory(mode, [(0.0, 400.0), (1.0, 100.0), (2.0, 50.0), (3.0, 20.0)])
    pipe = s.pipe
    # in this order, and never the obstacle path
    expected = ["traffic light zoom", "traffic lights", "steps and zebra crossings"]
    if mode == "hailo":
        expected.append("depth model")
    assert pipe.dropped == expected
    at = {lvl: t for t, lvl, _ in reversed(seen)}
    assert 1.0 <= at[1] < 1.2 and 2.0 <= at[2] < 2.2 and 3.0 <= at[3] < 3.2
    assert pipe.lights is None and pipe.patterns is None and pipe.depth is None
    assert s.audio.memory_level == 3              # voice unloaded, cache trimmed
    texts = [txt for _, kind, txt in s.audio.events if kind != "BEEP"]
    assert "memory low obstacle warnings only" in texts
    assert "stop" in texts                         # warnings still work after it
    t_low = min(t for t, k, txt in s.audio.events if txt.startswith("memory low"))
    assert any(k == "WARNING" and t > t_low for t, k, _ in s.audio.events)
    assert any(t > t_low for t, k, txt in s.audio.events if txt == "stop")
    s.close()


def test_plenty_of_memory_drops_nothing():
    s, _ = _run_with_memory("geometry", [(0.0, 400.0)])
    assert s.pipe.dropped == [] and s.pipe.cfg.modules.light_zoom
    assert not any("memory" in txt for _, _, txt in s.audio.events)
    s.close()


def test_a_failing_extra_is_switched_off_and_warnings_continue():
    cfg = load_config(None)
    sc = copy.deepcopy(scenarios()["approach_person"])
    sc.pitch_deg = cfg.mount.nominal_pitch_deg
    s = SimSession(sc, cfg, seed=1)

    def boom(*a, **k):
        raise MemoryError("no room")
    s.pipe.patterns.update = boom
    s.run()
    assert "steps and zebra crossings" in s.pipe.dropped
    assert "stop" in [txt for _, _, txt in s.audio.events]
    s.close()


def test_speech_keeps_the_voice_unloaded_and_trims_to_essentials(tmp_path):
    from soundvision.audio.tts import SpeechCache, essential_phrases

    class FakeVoice:
        name = "fake"

        def __init__(self):
            self.loaded, self.loads = True, 1

        def unload(self):
            self.loaded = False

        def synth(self, text):
            if not self.loaded:
                self.loaded, self.loads = True, self.loads + 1
            return np.ones(4800, dtype=np.float32) * 0.5, 48000

    sc = SpeechCache(48000, cache_dir=str(tmp_path))
    sc.backend = voice = FakeVoice()
    sc._fallback = False                      # no espeak-ng on this machine
    for p in ("stop", "traffic light", "appears red"):
        assert sc.get(p) is not None
    sc.save_memory(1)
    assert not voice.loaded
    assert sc.get("a new phrase") is None     # the big voice is not loaded again
    assert voice.loads == 1 and not voice.loaded
    assert sc.get("stop") is not None         # saved phrases still play
    sc.save_memory(3, essential_phrases())
    assert sc.cached("stop") is not None and sc.cached("traffic light") is None
    assert sc.get("traffic light") is not None    # back from the disk copy, no voice needed
    assert voice.loads == 1
