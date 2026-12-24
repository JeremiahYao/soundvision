"""No "stop" from the closing speed of a camera track only a few frames old
(docs/early_track_stops_progress.md). A far object's first few distances jump
by +-0.5 m and can look like 5 m/s: on main a replay starting mid-walk said
"stop" for a person standing 7 m ahead (tests/replays/sim_person_mid_walk)."""
import math

import pytest

from soundvision.alerts import AlertEngine
from soundvision.config import Config, load_config
from soundvision.geometry import CameraModel, GroundModel
from soundvision.perception import SceneBuilder
from soundvision.tracker import Track
from soundvision.types import Detection, Obstacle, Pose, Scene, SystemStatus

PITCH = math.radians(16.0)


def _said(obstacles, now=1.0, cfg=None):
    eng = AlertEngine(cfg or Config())
    scene = Scene(timestamp=now, obstacles=list(obstacles), free_sides=[], clear_confident=False)
    return [a.text for a in eng.update(scene, SystemStatus(), [], now)[0]]


def _camera(fwd, closing, confirmed, tid=1):
    return Obstacle("camera", "person", fwd, 0.0, True, closing_mps=closing, ttc_s=fwd / closing,
                    track_id=tid, class_id=0, clearance_m=0.0, closing_confirmed=confirmed)


# --- the setting --------------------------------------------------------------------

def test_the_new_setting_defaults_to_half_a_second_and_can_be_set():
    assert Config().alerts.camera_stop_min_history_s == 0.5
    cfg = load_config(None, {"alerts": {"camera_stop_min_history_s": 0.0}})
    assert cfg.alerts.camera_stop_min_history_s == 0.0


# --- the alert rule -------------------------------------------------------------------

def test_an_unconfirmed_far_camera_closing_speed_says_no_stop():
    # 7 m ahead "closing" at 5 m/s from three frames: ttc 1.4 s
    assert "stop" not in _said([_camera(7.0, 5.0, confirmed=False)])
    assert "stop" in _said([_camera(7.0, 5.0, confirmed=True)])


def test_within_urgent_distance_stop_comes_at_once_even_for_a_new_track():
    d = Config().alerts.urgent_distance_m
    assert "stop" in _said([_camera(d - 0.1, 1.0, confirmed=False)])


def test_ultrasonic_stops_are_untouched():
    us = Obstacle("ultrasonic", "obstacle", 1.0, 0.0, True, closing_mps=0.8, ttc_s=1.25)
    assert "stop" not in _said([us])           # 1.0 m at 0.8 m/s: beyond 0.8 m, slow
    us = Obstacle("ultrasonic", "obstacle", 0.7, 0.0, True, closing_mps=0.8, ttc_s=0.875)
    assert "stop" in _said([us])


def test_an_unconfirmed_obstacle_does_not_hide_a_stop_for_the_next_one():
    held = Obstacle("ultrasonic", "obstacle", 0.75, 0.0, True, closing_mps=0.8, ttc_s=0.94, held=True)
    assert "stop" in _said([_camera(6.0, 5.0, confirmed=False), held])


# --- box size history -------------------------------------------------------------------

def _track_with_sizes(heights, dt=1 / 15):
    tr = Track(1, Detection((0, 0, 10, 10), 0.9, 0), 0.0)
    for k, h in enumerate(heights):
        tr.add_size(k * dt, h)
    return tr


def test_size_ttc_from_a_growing_box():
    # 1.6 m tall bicycle from 12 m at 5 m/s: height ~ 1/distance
    heights = [600 / (12.0 - 5.0 * k / 15) for k in range(12)]
    tr = _track_with_sizes(heights)
    d_now = 12.0 - 5.0 * 11 / 15
    assert tr.size_ttc(0.5) == pytest.approx(d_now / 5.0, rel=0.25)
    assert _track_with_sizes([60.0] * 12).size_ttc(0.5) == float("inf")      # standing still
    assert _track_with_sizes(heights[:5]).size_ttc(0.5) == float("inf")      # 0.27 s: too short


# --- perception ---------------------------------------------------------------------------

def _builder(cfg=None):
    cfg = cfg or Config()
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    g = GroundModel(cam, cfg.mount.camera_height_m)
    g.set_pose(Pose(PITCH, 0.0, True))
    return SceneBuilder(cfg, g, (cam.height, cam.width)), g, cfg


def _box_at(g, fwd, height_m=1.7, width_m=0.5):
    u, v, _ = g.project([fwd, fwd, fwd], [-width_m / 2, width_m / 2, 0.0], [0.0, 0.0, height_m])
    return (float(u[0]), float(v[2]), float(u[1]), float(v[0]))


def _run_track(b, g, distances, dt=1 / 15, t0=0.0, heights=None):
    """A person track whose ground point lands at these distances."""
    tr = None
    out = None
    for k, d in enumerate(distances):
        now = t0 + k * dt
        box = _box_at(g, d, height_m=1.7 if heights is None else heights[k])
        det = Detection(box, 0.9, 0)
        if tr is None:
            tr = Track(1, det, now)
        else:
            tr.update(det, now)
        out = b.camera_obstacles([tr], now)
    return tr, out


def test_a_new_far_track_with_jumpy_distances_is_not_confirmed():
    b, g, cfg = _builder()
    # the replay's numbers: 7.06, 7.00, 6.42 m in 0.13 s
    tr, out = _run_track(b, g, [7.3, 7.06, 7.00, 6.42])
    (o,) = out
    assert o.closing_mps > cfg.alerts.urgent_moving_mps and o.ttc_s <= cfg.alerts.urgent_ttc_s
    assert not o.closing_confirmed
    assert "stop" not in _said(out)


def test_the_same_track_is_confirmed_once_measured_long_enough():
    b, g, cfg = _builder()
    walk = [7.0 - 0.8 * k / 15 for k in range(12)]       # 0.73 s of steady closing
    tr, out = _run_track(b, g, walk)
    assert out[0].closing_confirmed


def test_a_young_track_whose_box_has_been_growing_fast_is_confirmed():
    """A bicycle tracked from 14 m: too far for a distance at first, but its
    box grows the whole time, so its closing speed is trusted at once."""
    b, g, cfg = _builder()
    dt = 1 / 15
    tr = Track(1, Detection(_box_at(g, 14.0, 1.6), 0.9, 0), 0.0)
    t = 0.0
    out = None
    for k in range(1, 22):                       # to 1.4 s, 7 m ahead
        t = k * dt
        d = 14.0 - 5.0 * t
        tr.update(Detection(_box_at(g, d, 1.6), 0.9, 0), t)
        out = b.camera_obstacles([tr], t)
    assert tr.span() < cfg.alerts.camera_stop_min_history_s
    (o,) = out
    assert o.closing_confirmed and "stop" in _said(out)


def test_turning_the_setting_off_trusts_every_closing_speed():
    cfg = load_config(None, {"alerts": {"camera_stop_min_history_s": 0.0}})
    b, g, _ = _builder(cfg)
    tr, out = _run_track(b, g, [7.3, 7.06, 7.00, 6.42])
    assert out[0].closing_confirmed and "stop" in _said(out, cfg=cfg)


def test_an_echo_gives_an_unconfirmed_camera_object_its_own_closing_speed():
    b, g, cfg = _builder()
    cam = _camera(1.5, 4.0, confirmed=False)
    us = Obstacle("ultrasonic", "obstacle", 1.4, 0.0, True, closing_mps=0.8, ttc_s=1.75)
    b.camera_obstacles = lambda *a, **k: [cam]
    b.ultrasonic_obstacles = lambda *a, **k: [us]
    scene = b.build(1.0, Pose(PITCH, 0.0, True), [], None, None, 1.4, True, [], ultrasonic_t=1.0)
    (o,) = [o for o in scene.obstacles if o.source == "camera"]
    assert o.closing_mps == 0.8 and o.closing_confirmed and o.forward_m == pytest.approx(1.4)
