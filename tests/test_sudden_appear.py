"""Someone appears suddenly close: a person steps out of a doorway into the
path. Their camera track is new, so these check that the 0.5 s rule for new
tracks (alerts.camera_stop_min_history_s) never makes a real "stop" late
(docs/sudden_appear_progress.md)."""
import copy
import math

import pytest

from soundvision.alerts import AlertEngine
from soundvision.app import run_scenario
from soundvision.config import Config, load_config
from soundvision.geometry import CameraModel, GroundModel
from soundvision.perception import SceneBuilder
from soundvision.sim import STOP_IN_TIME, Scenario, SimObject, SimSpecs, SimWorld, scenarios
from soundvision.simsession import SimSession
from soundvision.tracker import Track
from soundvision.types import Detection, Pose, Scene, SystemStatus

PITCH = math.radians(16.0)
SUDDEN = ["step_out_25", "step_out_15", "step_out_toward", "step_out_side"]


def _said(obstacles, now=1.0):
    eng = AlertEngine(Config())
    scene = Scene(timestamp=now, obstacles=list(obstacles), free_sides=[], clear_confident=False)
    return [a.text for a in eng.update(scene, SystemStatus(), [], now)[0]]


def _builder(cfg=None):
    cfg = cfg or Config()
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    g = GroundModel(cam, cfg.mount.camera_height_m)
    g.set_pose(Pose(PITCH, 0.0, True))
    return SceneBuilder(cfg, g, (cam.height, cam.width)), g, cfg


def _box_at(g, fwd, height_m=1.7, width_m=0.5):
    u, v, _ = g.project([fwd, fwd, fwd], [-width_m / 2, width_m / 2, 0.0], [0.0, 0.0, height_m])
    return (float(u[0]), float(v[2]), float(u[1]), float(v[0]))


# --- the scenarios ----------------------------------------------------------------------------

def test_the_four_scenarios_are_checked_for_stop_in_time():
    sc = scenarios()
    for n in SUDDEN:
        assert n in STOP_IN_TIME and sc[n].stop_in_time and sc[n].steps_in_at is not None


@pytest.mark.parametrize("name,ahead", [("step_out_25", 2.5), ("step_out_15", 1.5),
                                        ("step_out_toward", 2.5), ("step_out_side", 2.5)])
def test_they_step_into_the_path_at_the_given_distance(name, ahead):
    s = SimSession(copy.deepcopy(scenarios()[name]), Config())
    d_in = None
    while not s.done and d_in is None:
        s.step()
        if s.world.t >= s.sc.steps_in_at - 1e-9:
            d_in = s._truth()[0]
    s.close()
    assert d_in == pytest.approx(ahead, abs=0.1)


def test_step_out_side_ends_beside_the_ultrasonic_beam():
    p = scenarios()["step_out_side"].objects[0]
    w = SimWorld(copy.deepcopy(scenarios()["step_out_side"]), Config(),
                 CameraModel(Config().camera.width, Config().camera.height, Config().camera.diag_fov_deg))
    while w.t < 2.0:
        w.step(1 / 15)
    o = w.sc.objects[0]
    assert o.lateral == pytest.approx(-0.5, abs=0.01) and o.v_lateral == 0.0
    assert abs(o.lateral) - p.width / 2 == pytest.approx(0.25, abs=0.01)


def test_the_deadline_for_something_stepping_in_is_the_first_measurable_moment():
    s = SimSession(copy.deepcopy(scenarios()["step_out_toward"]), Config())
    s.run()
    need, allowance = s.stop_deadline()
    # the rule alone says 1.8 m/s x 1.5 s = 2.7 m: before they even step out
    frames = (s.world.specs.detect_latency_frames + 3) / s.fps
    assert need == pytest.approx(s._d_in - 1.8 * frames) and need < 2.7
    s.close()
    # with nothing stepping in, it is the rule's own distance as before
    s = SimSession(copy.deepcopy(scenarios()["person_walking_toward"]), Config())
    assert s.stop_deadline()[0] == pytest.approx(2.7)
    s.close()


@pytest.mark.parametrize("fps", [19.4, 14.9, 9.0, 6.9])
@pytest.mark.parametrize("name", SUDDEN)
def test_stop_in_time_at_every_frame_rate(name, fps):
    cfg = load_config(None)
    cfg.detector.backend = "sim"
    ok, _ = run_scenario(name, cfg, fps=fps, echo=False)
    assert ok


@pytest.mark.parametrize("seed", [2, 3, 7, 40])
def test_the_new_track_rule_does_not_make_this_stop_late(seed):
    """Before the fix the 0.5 s rule made step_out_toward's "stop" 0.2-0.4 m
    late at 14.9-19.4 fps; it must now come when it would with the rule off.
    (Seeds 2, 3 and 40 were late with the rule off too: the distance lagged.
    Seed 7: the side position lagged, "beside the path".)"""
    stops = {}
    for mh in (0.5, 0.0):
        cfg = load_config(None, {"alerts": {"camera_stop_min_history_s": mh}})
        cfg.detector.backend = "sim"
        sc = copy.deepcopy(scenarios()["step_out_toward"])
        sc.pitch_deg = cfg.mount.nominal_pitch_deg
        specs = SimSpecs.from_config(cfg)
        specs.process_fps = 19.4
        s = SimSession(sc, cfg, specs=specs, seed=seed)
        s.run()
        stops[mh] = s.metrics.stops[0].t
        assert s.stop_lateness() <= 0.0
        s.close()
    assert stops[0.5] <= stops[0.0] + 1 / 19.4 + 1e-6


# --- the box-height estimate for something close ------------------------------------------------

def _sizes(heights, dt=1 / 15):
    tr = Track(1, Detection((0, 0, 10, 10), 0.9, 0), 0.0)
    for k, h in enumerate(heights):
        tr.add_size(k * dt, h)
    return tr


def test_size_ttc_now_is_exact_for_steady_closing_and_the_log_fit_lags():
    # 2.5 m at 1.8 m/s: height ~ 1 / distance
    d = [2.5 - 1.8 * k / 15 for k in range(6)]
    tr = _sizes([450 / x for x in d])
    assert tr.size_ttc_now() == pytest.approx(d[-1] / 1.8, rel=1e-6)
    assert tr.size_ttc(0.0) > 1.1 * d[-1] / 1.8
    assert _sizes([200.0] * 6).size_ttc_now() == float("inf")          # not growing
    assert _sizes([200.0, 210.0]).size_ttc_now() == float("inf")       # two boxes: too few


def _step_out_track(b, g, frames, lag=0.6):
    """A person 2.4 m ahead closing at 1.8 m/s, whose foot point reads only
    `lag` of the true approach (as when stepping in sideways); the box height
    is true."""
    tr = None
    out = None
    for k in range(frames):
        now = k / 15
        d = 2.4 - 1.8 * now
        x1, y1, x2, y2 = _box_at(g, d)
        y_foot = _box_at(g, 2.4 - lag * 1.8 * now)[3]
        det = Detection((x1, y_foot - (y2 - y1), x2, y_foot), 0.9, 0)    # true height, lagging foot
        if tr is None:
            tr = Track(1, det, now)
        else:
            tr.update(det, now)
        out = b.camera_obstacles([tr], now)
    return tr, out


def test_a_new_close_track_coming_fast_gets_stop_from_its_first_boxes():
    b, g, cfg = _builder()
    tr, out = _step_out_track(b, g, 5)              # 0.27 s old: under the 0.5 s
    assert tr.span() < cfg.alerts.camera_stop_min_history_s
    (o,) = out
    assert tr.closing_speed() < cfg.alerts.urgent_moving_mps      # the distance lags
    assert o.closing_confirmed and o.ttc_s <= cfg.alerts.urgent_ttc_s
    assert "stop" in _said(out)


def test_far_boxes_get_no_box_height_estimate():
    b, g, cfg = _builder()
    tr = _sizes([60 + 3 * k for k in range(6)])     # small, far, growing (noise or not)
    assert tr.size_ttc_now() < 3.0
    assert b._near_size_ttc(tr, 3.0) == float("inf")
    assert b._near_size_ttc(tr, 2.6) == tr.size_ttc_now()


def test_a_person_standing_ahead_of_a_walking_user_gets_no_early_stop():
    """2.4 m ahead, the user walking at 0.8 m/s: the box grows slowly (3 s to
    contact), so the box height says nothing yet; "stop" at 0.8 m as before."""
    b, g, cfg = _builder()
    tr, out = None, None
    for k in range(6):
        now = k / 15
        det = Detection(_box_at(g, 2.4 - 0.8 * now), 0.9, 0)
        if tr is None:
            tr = Track(1, det, now)
        else:
            tr.update(det, now)
        out = b.camera_obstacles([tr], now)
    assert "stop" not in _said(out)


# --- someone crossing into the path ------------------------------------------------------------

def _sideways_track(b, g, lat0, lat_speed, frames=6, fwd0=2.3, closing=1.8):
    tr = out = None
    for k in range(frames):
        now = k / 15
        d, lat = fwd0 - closing * now, lat0 + lat_speed * now
        u, v, _ = g.project([d, d, d], [lat - 0.25, lat + 0.25, lat], [0.0, 0.0, 1.7])
        det = Detection((float(u[0]), float(v[2]), float(u[1]), float(v[0])), 0.9, 0)
        if tr is None:
            tr = Track(1, det, now)
        else:
            tr.update(det, now)
        out = b.camera_obstacles([tr], now)
    return out


def test_someone_crossing_the_walking_line_before_contact_counts_as_in_the_path():
    b, g, cfg = _builder()
    (o,) = _sideways_track(b, g, -0.9, 1.5)       # stepping in from the left at 1.5 m/s
    assert o.lateral_m < -0.4 and o.ttc_s <= cfg.alerts.urgent_ttc_s
    assert o.in_corridor and o.clearance_m == 0.0 and "stop" in _said([o])


def test_someone_beside_the_path_not_moving_in_still_gets_no_stop():
    b, g, cfg = _builder()
    (o,) = _sideways_track(b, g, -0.9, 0.0)
    assert o.clearance_m >= cfg.corridor.stop_half_width_m and "stop" not in _said([o])
    (o,) = _sideways_track(b, g, -0.9, -1.0)      # moving away from the path
    assert "stop" not in _said([o])


# --- the simulator: a person moving along a schedule of speeds ---------------------------------

def test_a_schedule_of_speeds_is_followed_exactly_between_frames():
    cfg = load_config(None)
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    person = SimObject(0, 3.0, -1.0, moves=[(1.0, -1.0, 1.5), (1.3, -1.0, 0.0)])
    for fps in (19.4, 6.9):
        w = SimWorld(Scenario("t", "", 3.0, user_speed=0.5, objects=[copy.deepcopy(person)]), cfg, cam)
        while w.t < 2.0 - 1e-9:
            w.step(min(1 / fps, 2.0 - w.t))
        o = w.sc.objects[0]
        assert o.lateral == pytest.approx(-1.0 + 1.5 * 0.3)            # stopped exactly at 1.3 s
        assert o.forward == pytest.approx(3.0 - 0.5 * 2.0 - 1.0 * 1.0)  # walked toward from 1.0 s
        assert (o.v_forward, o.v_lateral) == (-1.0, 0.0)
        # a reading between frames sees it where it was then
        with w._rewound(1.15):
            assert o.lateral == pytest.approx(-1.0 + 1.5 * 0.15)
            assert o.forward == pytest.approx(3.0 - 0.5 * 1.15 - 1.0 * 0.15)
        assert o.lateral == pytest.approx(-0.55)
