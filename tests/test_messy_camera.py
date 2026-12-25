"""The simulator's messy camera (`--camera messy`): boxes that jump in size,
flicker and merge, like the real Pi's (docs/messy_camera_progress.md)."""
import copy
import csv
import dataclasses
import sys
from pathlib import Path

import pytest

import soundvision.perception as perception
import soundvision.tracker as tracker
from soundvision.config import Config, load_config
from soundvision.geometry import CameraModel
from soundvision.sim import CAMERAS, MESSY_CAMERA, Scenario, SimObject, SimSpecs, SimWorld, scenarios
from soundvision.simsession import SimSession
from soundvision.tracker import Tracker

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import box_noise as bn  # noqa: E402


def _cam(cfg):
    return CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)


def _world(objects, **specs):
    cfg = Config()
    sc = Scenario("t", "", 1e6, user_speed=0.0, objects=objects)
    sp = dataclasses.replace(SimSpecs(), detect_latency_frames=0, p_detect_large=1.0, **specs)
    return SimWorld(sc, cfg, _cam(cfg), specs=sp)


def _person(fwd=3.0, lat=0.0):
    return SimObject(0, fwd, lat)


# --- the settings -------------------------------------------------------------------------------

def test_the_clean_camera_is_the_simulator_as_it_was():
    sp = SimSpecs()
    assert not sp.messy and sp.box_jitter_px == 2.0
    assert SimSpecs.from_config(Config()) == SimSpecs.from_config(Config(), "clean")
    assert sp.with_camera("clean") == sp


def test_the_messy_camera_has_the_first_guesses():
    sp = SimSpecs().with_camera("messy")
    assert sp.messy
    assert MESSY_CAMERA == dict(box_jitter_px=6.0, box_top_jump_p=0.15, box_top_jump_lo=0.3,
                                box_top_jump_hi=1.3, box_bottom_jump_p=0.05, box_bottom_jump_max=0.25,
                                box_extra_miss_p=0.10, box_merge_p=0.05)
    assert all(getattr(sp, k) == v for k, v in MESSY_CAMERA.items())
    assert set(CAMERAS) == {"clean", "messy"}
    with pytest.raises(ValueError):
        SimSpecs().with_camera("foggy")
    assert any("Messy camera" in line for line in sp.describe(Config(), _cam(Config())))


# --- each effect ---------------------------------------------------------------------------------

def _boxes(w, n=400):
    out = []
    for _ in range(n):
        w.step(1 / 15)
        out.append(w.detections())
    return out


def test_jitter_only_moves_each_edge_by_up_to_the_setting():
    clean = _boxes(_world([_person()], box_jitter_px=0.0), 1)[0][0].box
    for frame in _boxes(_world([_person()], box_jitter_px=6.0)):
        (d,) = frame
        assert all(abs(a - b) <= 6.0 + 1e-9 for a, b in zip(d.box, clean))


def test_a_top_jump_changes_the_height_and_keeps_the_bottom():
    w = _world([_person()], box_jitter_px=0.0)
    (real,) = _boxes(w, 1)[0]
    ratios = []
    for frame in _boxes(_world([_person()], box_jitter_px=0.0, box_top_jump_p=1.0, box_top_jump_lo=0.3,
                               box_top_jump_hi=1.3)):
        (d,) = frame
        assert d.box[3] == pytest.approx(real.box[3]) and d.box[0] == pytest.approx(real.box[0])
        ratios.append(d.height / real.height)
    assert 0.3 - 1e-9 <= min(ratios) < 0.4 and 1.2 < max(ratios) <= 1.3 + 1e-9


def test_a_bottom_jump_moves_the_bottom_edge_up_or_down():
    (real,) = _boxes(_world([_person()], box_jitter_px=0.0), 1)[0]
    moves = []
    for frame in _boxes(_world([_person()], box_jitter_px=0.0, box_bottom_jump_p=1.0, box_bottom_jump_max=0.25)):
        (d,) = frame
        assert d.box[1] == pytest.approx(real.box[1])
        moves.append((d.box[3] - real.box[3]) / real.height)
    assert -0.25 <= min(moves) < -0.2 and 0.2 < max(moves) <= 0.25


def test_extra_misses():
    frames = _boxes(_world([_person()], box_extra_miss_p=0.10), 2000)
    missed = sum(1 for f in frames if not f) / len(frames)
    assert missed == pytest.approx(0.10, abs=0.02)
    assert all(f for f in _boxes(_world([_person()], box_extra_miss_p=0.0), 200))


def test_two_close_boxes_merge_into_one_round_both():
    near = [_person(3.0, 0.0), _person(3.0, 0.6)]
    (a, b) = _boxes(_world(copy.deepcopy(near), box_jitter_px=0.0), 1)[0]
    (m,) = _boxes(_world(copy.deepcopy(near), box_jitter_px=0.0, box_merge_p=1.0), 1)[0]
    assert m.box == (min(a.box[0], b.box[0]), min(a.box[1], b.box[1]),
                     max(a.box[2], b.box[2]), max(a.box[3], b.box[3]))
    far = [_person(3.0, -1.5), _person(3.0, 1.5)]          # not close: never merged
    assert all(len(f) == 2 for f in _boxes(_world(far, box_jitter_px=0.0, box_merge_p=1.0), 50))


# --- tools/box_noise.py measures what the simulator does -------------------------------------------

def test_box_noise_measures_the_simulated_messy_camera(tmp_path):
    """Two people (one walking up and back, one across), the messy camera,
    the real tracker: box_noise finds the settings again."""
    cfg = Config()
    walker = SimObject(0, 6.0, 0.1, moves=[(t, v, 0.0) for t, v in
                                            [(k * 4.0, -1.0 if k % 2 == 0 else 1.0) for k in range(60)]])
    crosser = SimObject(0, 4.0, -1.2, moves=[(t, 0.0, v) for t, v in
                                              [(k * 2.0, 1.2 if k % 2 == 0 else -1.2) for k in range(120)]])
    sc = Scenario("t", "", 1e6, user_speed=0.0, objects=[walker, crosser])
    sp = SimSpecs().with_camera("messy")
    sp = dataclasses.replace(sp, detect_latency_frames=0, p_detect_large=1.0)
    w = SimWorld(sc, cfg, _cam(cfg), specs=sp)
    tr = Tracker()
    path = tmp_path / "boxes.csv"
    with open(path, "w", newline="") as f:
        out = csv.writer(f)
        out.writerow(["t_s", "frame", "track_id", "class_id", "label", "score", "x1", "y1", "x2", "y2"])
        for n in range(1, 3601):
            w.step(1 / 15)
            dets = w.detections()
            tracks = tr.update(dets, w.t)
            owner = {id(t.det): t.id for t in tracks}
            if not dets:
                out.writerow([f"{w.t:.4f}", n] + [""] * 8)
            for d in dets:
                out.writerow([f"{w.t:.4f}", n, owner.get(id(d), ""), d.class_id, d.label, d.score, *d.box])
    s = bn.settings(bn.measure(*bn.read_boxes(path)))
    assert s["box_jitter_px"] == pytest.approx(6.0, abs=1.0)
    assert s["box_top_jump_p"] == pytest.approx(0.15, abs=0.05)
    assert s["box_top_jump_lo"] == pytest.approx(0.3, abs=0.1)
    assert s["box_extra_miss_p"] == pytest.approx(0.10, abs=0.03)
    assert s["box_bottom_jump_p"] == pytest.approx(0.05, abs=0.03)


# --- what the messy camera finds ---------------------------------------------------------------------

def _bike(seed):
    cfg = load_config(None)
    sc = copy.deepcopy(scenarios()["bicycle_fast"])
    sc.pitch_deg = cfg.mount.nominal_pitch_deg
    s = SimSession(sc, cfg, specs=SimSpecs.from_config(cfg, "messy"), seed=seed)
    s.run()
    s.close()
    return s


def _old_size_ttc_now(self, window_s=0.8):
    """Track.size_ttc_now as it was on the Pi on day one: an ordinary
    least-squares line through 1 / height of every box."""
    if not self.sizes:
        return float("inf")
    t_end = self.sizes[-1][0]
    pts = [(t, 1.0 / h) for t, h in self.sizes if t_end - t <= window_s and h > 0]
    slope = tracker.fit_slope(pts)
    if slope is None or slope >= 0.0:
        return float("inf")
    n = len(pts)
    now_v = sum(v for _, v in pts) / n + slope * (t_end - sum(t for t, _ in pts) / n)
    return 0.0 if now_v <= 0.0 else now_v / -slope


def test_the_messy_camera_finds_the_pi_crash_that_the_clean_one_never_did(monkeypatch):
    """Day one on the Pi: ZeroDivisionError in camera_obstacles, from a box
    much smaller than the next ones. With the code of that day (the old box
    height fit, without PR #17's guard), the messy camera finds it in
    bicycle_fast (seeds 6, 87, 111, 127, 136 of 1-200 at 15 fps); the clean
    camera never did. Today it can't happen twice over: the guard, and the
    fit that leaves jumped boxes out."""
    monkeypatch.setattr(perception, "MIN_TTC_S", 0.0)
    _bike(6)                                          # today's fit alone: no crash
    monkeypatch.setattr(tracker.Track, "size_ttc_now", _old_size_ttc_now)
    with pytest.raises(ZeroDivisionError):
        _bike(6)                                      # the code of that day
    monkeypatch.setattr(perception, "MIN_TTC_S", 0.05)
    _bike(6)                                          # with PR #17's guard: no crash


def test_the_command_line_takes_the_camera_and_a_seed(capsys):
    from soundvision.app import main
    main(["--sim", "glass_door", "--camera", "messy", "--seed", "3", "--config", "none"])
    out = capsys.readouterr().out
    assert "Simulating a messy camera" in out and "Random seed 3" in out and "glass_door" in out
