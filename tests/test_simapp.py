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
