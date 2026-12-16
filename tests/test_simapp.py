"""Smoke test for the simulator app window. Skipped where there is no Tk or no display."""
import os
import sys
from pathlib import Path

import pytest

tk = pytest.importorskip("tkinter")
ROOT = Path(__file__).resolve().parent.parent


@pytest.fixture
def app():
    if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
        pytest.skip("no display")
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip("Tk cannot open a window here")
    root.withdraw()
    from soundvision.simapp import App
    a = App(root, ROOT)
    yield a
    a.close()           # wait for the speech/sound-card thread before Tk and Python go
    root.destroy()


def test_every_scenario_builds_from_the_form(app):
    for name in app.code.sim.scenarios():
        app.scenario_var.set(name)
        app.on_scenario()
        cfg, specs, sc, seed = app.build()
        assert sc.name == name and specs.process_fps > 0


def test_form_changes_reach_the_config(app):
    app.vars["mount.camera_height_m"].set("1.2")
    app.vars["depth.mode"].set("hailo")
    app.vars["spec.process_fps"].set("10")
    cfg, specs, sc, seed = app.build()
    assert cfg.mount.camera_height_m == pytest.approx(1.2)
    assert cfg.depth.mode == "hailo" and specs.process_fps == pytest.approx(10)
    app.reset_settings()
    cfg, specs, sc, seed = app.build()
    assert cfg.mount.camera_height_m == pytest.approx(1.3) and cfg.depth.mode == "geometry"


def test_run_all_uses_the_loaded_config_and_the_form(app, tmp_path, monkeypatch):
    own = tmp_path / "mine.yaml"
    own.write_text("ultrasonic:\n  hold_s: 0.9\n")
    app.base_config = own                       # as after "Load config.yaml"
    app.vars["mount.camera_height_m"].set("1.2")
    seen = []

    class FakeSession:
        def __init__(self, sc, cfg, specs=None, **kw):
            seen.append(cfg)
            self.metrics = type("M", (), {"summary": lambda self: []})()

        def run(self):
            pass

        def verdict(self):
            return True, [], []

        def close(self):
            pass
    monkeypatch.setattr(app.code.simsession, "SimSession", FakeSession)
    app.run_all()
    app.runner.join(timeout=10)
    assert len(seen) == len(app.code.sim.scenarios())
    assert all(c.ultrasonic.hold_s == pytest.approx(0.9) for c in seen)
    assert all(c.mount.camera_height_m == pytest.approx(1.2) for c in seen)


def test_closing_waits_for_the_background_speech_threads(app):
    """The CI crash ("Segmentation fault" after the tests passed): the window
    went while a background thread was still inside the sound library."""
    import threading
    app.close()
    alive = [t.name for t in threading.enumerate() if t.name in ("speech-init", "speech-prewarm")]
    assert alive == []
    assert app.runner is None
