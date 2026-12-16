import math

import numpy as np
import pytest

from soundvision.alerts import AlertEngine
from soundvision.app import run_scenario
from soundvision.audio.system import _Mixer
from soundvision.audio.tones import make_tones, pan_stereo
from soundvision.config import Config
from soundvision.depth import DepthScaler, postprocess, scan_corridor
from soundvision.geometry import CameraModel, GroundModel
from soundvision.modules.traffic_light import classify_light
from soundvision.monitors import Monitors
from soundvision.sensors.buttons import AHEAD_HOLD, AHEAD_PRESS, MODE_PRESS
from soundvision.sim import scenarios
from soundvision.types import Obstacle, Pose, Priority, Scene, SystemStatus


def scene(obstacles, clear=False, free=()):
    return Scene(timestamp=0.0, obstacles=list(obstacles), free_sides=list(free),
                 clear_confident=clear)


# --- alert engine -------------------------------------------------------------

def test_fast_bicycle_gets_urgent_stop():
    eng = AlertEngine(Config())
    o = Obstacle("camera", "bicycle", 6.0, -0.1, True, closing_mps=5.0, ttc_s=1.2, track_id=3)
    alerts, _ = eng.update(scene([o]), SystemStatus(), [], 1.0)
    assert alerts[0].priority == Priority.URGENT and alerts[0].text == "stop"
    assert alerts[0].interrupt


def test_slow_far_object_is_not_urgent():
    eng = AlertEngine(Config())
    o = Obstacle("camera", "person", 1.8, 0.0, True, closing_mps=1.2, ttc_s=1.5, track_id=1)
    alerts, beep = eng.update(scene([o]), SystemStatus(), [], 1.0)
    assert all(a.priority != Priority.URGENT for a in alerts)
    assert beep is not None and alerts[0].text == "person ahead near"


def test_warning_wording_with_head_height_and_space():
    eng = AlertEngine(Config())
    o = Obstacle("depth", "obstacle", 1.5, -0.4, True, height_band="head")
    alerts, beep = eng.update(scene([o], free=["right"]), SystemStatus(), [], 0.0)
    assert alerts[0].text == "obstacle at head height ahead left near, space on right"
    assert beep.pan < 0


def test_beeps_get_faster_when_closer():
    eng = AlertEngine(Config())
    _, far = eng.update(scene([Obstacle("camera", "person", 2.8, 0.0, True, track_id=1)]),
                        SystemStatus(), [], 0.0)
    _, near = eng.update(scene([Obstacle("camera", "person", 1.1, 0.0, True, track_id=1)]),
                         SystemStatus(), [], 0.1)
    assert near.interval_s < far.interval_s


def test_path_clear_needs_confidence_and_a_previous_warning():
    eng = AlertEngine(Config())
    st = SystemStatus()
    # confident but no warning before: stay quiet
    for t in range(6):
        alerts, _ = eng.update(scene([], clear=True), st, [], float(t))
        assert not alerts
    eng.update(scene([Obstacle("camera", "person", 2.0, 0.0, True, track_id=1)]), st, [], 10.0)
    # not confident (e.g. no ultrasonic/depth): never say path clear
    for t in range(11, 20):
        alerts, _ = eng.update(scene([], clear=False), st, [], float(t))
        assert not alerts
    said = []
    for t in range(20, 26):
        alerts, _ = eng.update(scene([], clear=True), st, [], float(t))
        said += [a.text for a in alerts]
    assert said == ["path clear"]


def test_view_blocked_prevents_path_clear():
    st = SystemStatus(view_blocked=True)
    assert not st.can_confirm_clear


def test_buttons():
    eng = AlertEngine(Config())
    sc = scene([Obstacle("camera", "car", 4.0, 1.5, False, track_id=2)])
    a = eng.on_button(AHEAD_PRESS, sc, SystemStatus(), 50.0, 0.0)[0]
    assert a.text == "car ahead right far"
    a = eng.on_button(AHEAD_HOLD, sc, SystemStatus(), 47.0, 0.0)[0]
    assert a.text == "battery estimate 45 percent"
    a = eng.on_button(MODE_PRESS, sc, SystemStatus(), 50.0, 0.0)[0]
    assert a.text == "quiet mode on" and eng.quiet


def test_quiet_mode_shortens_warning_distance():
    eng = AlertEngine(Config())
    eng.quiet = True
    _, beep = eng.update(scene([Obstacle("camera", "person", 2.0, 0.0, True, track_id=1)]),
                         SystemStatus(), [], 0.0)
    assert beep is None


def test_rear_warning():
    eng = AlertEngine(Config())
    o = Obstacle("radar", "something", -4.0, 0.2, False, closing_mps=3.0, ttc_s=1.3, behind=True)
    alerts, beep = eng.update(scene([o]), SystemStatus(), [], 0.0)
    assert [a.text for a in alerts] == ["approaching from behind"] and beep is None


# --- monitors -------------------------------------------------------------------

def test_monitor_dark_frame_blocks_view_after_hold():
    cfg = Config()
    m = Monitors(cfg.monitors, cfg.mount, 0.0, read_hw=False)
    dark = np.zeros((480, 640, 3), np.uint8)
    st = m.update(0.0, dark, None)
    assert not st.view_blocked
    st = m.update(2.5, dark, None)
    assert st.view_blocked and st.events[0].fragments == ["view blocked"]


def test_battery_estimate_and_warnings():
    cfg = Config()
    m = Monitors(cfg.monitors, cfg.mount, 0.0, read_hw=False)
    hours_to_30 = 0.7 * 72 * 0.8 / 8.0
    st = m.update(hours_to_30 * 3600 + 1, None, None)
    assert st.battery_pct == pytest.approx(30, abs=0.5)
    assert any(e.key == "battery30" for e in st.events)


def test_tilt_monitor():
    cfg = Config()
    m = Monitors(cfg.monitors, cfg.mount, 0.0, read_hw=False)
    pose = Pose(math.radians(50), 0.0, from_imu=True)
    m.update(0.0, None, pose)
    st = m.update(3.5, None, pose)
    assert not st.pose_ok and any(e.fragments == ["adjust device"] for e in st.events)


def _adjust_said(pitch_of_t, seconds=30.0, dt=1 / 15):
    cfg = Config()
    m = Monitors(cfg.monitors, cfg.mount, 0.0, read_hw=False)
    t, said = 0.0, False
    while t < seconds:
        st = m.update(t, None, Pose(pitch_of_t(t), 0.0, from_imu=True, timestamp=t))
        said |= any(e.fragments == ["adjust device"] for e in st.events)
        t += dt
    return said


@pytest.mark.parametrize("bounce_deg", [1.5, 3.0, 5.0])
def test_walking_at_the_casing_tilt_never_says_adjust_device(bounce_deg):
    from soundvision.sim import Scenario, SimWorld
    cfg = Config()
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    sc = Scenario("walk", "", duration=30.0, user_speed=1.2, pitch_deg=16.0, bounce_deg=bounce_deg)
    world = SimWorld(sc, cfg, cam)

    def pitch(t):
        world.t = t
        return world.pose().pitch_rad          # chest bounce plus tilt-sensor noise
    assert not _adjust_said(pitch)


@pytest.mark.parametrize("deg", [5.0, 25.0])
def test_steady_wrong_tilt_says_adjust_device(deg):
    assert _adjust_said(lambda t: math.radians(deg), seconds=5.0)


def test_adjust_device_limits_fit_the_casing():
    m = Config().mount
    assert m.pitch_min_deg < 15.0 and m.pitch_max_deg > 17.0
    assert 9.0 <= m.pitch_min_deg <= 11.0 and 21.0 <= m.pitch_max_deg <= 23.0


# --- traffic light colour ----------------------------------------------------------

def _light(bgr, where="top"):
    crop = np.full((40, 16, 3), 25, np.uint8)
    rows = slice(4, 14) if where == "top" else slice(26, 36)
    crop[rows, 3:13] = bgr
    return crop


def test_classify_light():
    # red lamp at the top of the signal head, green at the bottom
    assert classify_light(_light((40, 40, 255), "top")) == "red"
    assert classify_light(_light((170, 255, 60), "bottom")) == "green"
    assert classify_light(np.full((40, 16, 3), 25, np.uint8)) is None


def test_classify_light_distrusts_colour_in_the_wrong_place():
    # A green reading at the top of an upright signal head is not trusted
    # (it is more likely a reflection or background than the green lamp).
    assert classify_light(_light((170, 255, 60), "top")) is None
    assert classify_light(_light((40, 40, 255), "bottom")) is None


# --- depth scaling and corridor -----------------------------------------------------

def _depth_scene(pitch=10.0):
    cfg = Config()
    cam = CameraModel(160, 120, 120.0)
    g = GroundModel(cam, 1.3)
    g.set_pose(Pose(math.radians(pitch), 0.0))
    vv, uu = np.mgrid[0:120, 0:160].astype(float)
    z = g.ground_depth(uu + 0.5, vv + 0.5)   # depth at pixel centres
    z = np.where(np.isfinite(z), np.minimum(z, 30.0), 30.0)
    return cfg, cam, g, uu, vv, z


def test_depth_scaler_recovers_metres_from_ground():
    cfg, cam, g, uu, vv, z = _depth_scene()
    rel = (z - 0.4) / 2.5          # model output with unknown scale and shift
    sc = DepthScaler(cfg.depth)
    assert sc.update(rel, g, (120, 160), [], 0.0)
    metric = sc.to_metric(rel)
    mask = z < 8
    assert np.allclose(metric[mask], z[mask], rtol=0.02)


def test_corridor_scan_finds_unknown_obstacle_at_head_height():
    cfg, cam, g, uu, vv, z = _depth_scene()
    # a signboard 2.5 m ahead, 1.4-2.0 m above the ground, across the path
    f_box = 2.5
    p = g.pitch
    zb = f_box * math.cos(p) + (1.3 - 1.7) * math.sin(p)
    u1, v1, _ = g.project(f_box, -0.4, 2.0)
    u2, v2, _ = g.project(f_box, 0.4, 1.4)
    z = z.copy()
    z[int(v1):int(v2), int(u1):int(u2)] = zb
    obs, lb, rb, clear_to = scan_corridor(z, g, (120, 160), cfg.depth, cfg.corridor, cfg.mount)
    assert obs is not None
    assert obs.forward_m == pytest.approx(f_box, abs=0.2)
    assert obs.height_band == "head"
    assert clear_to == pytest.approx(f_box, abs=0.2)


def test_corridor_scan_empty_ground_is_clear():
    cfg, cam, g, uu, vv, z = _depth_scene()
    obs, lb, rb, clear_to = scan_corridor(z, g, (120, 160), cfg.depth, cfg.corridor, cfg.mount)
    assert obs is None and not lb and not rb


def test_scdepth_postprocess_is_monotonic():
    raw = np.linspace(-5, 5, 50)
    rel = postprocess(raw, "scdepthv3")
    assert np.all(np.diff(rel) < 0)  # larger logits = nearer


# --- audio mixer ----------------------------------------------------------------------

def test_mixer_priority_interrupt_and_beeps():
    sr = 8000
    tones = make_tones(sr)
    m = _Mixer(sr, tones["beep"], 1.0)
    info = pan_stereo(np.full(sr, 0.1, np.float32), 0.0)
    urgent = pan_stereo(np.full(100, 0.5, np.float32), 0.0)
    m.submit(Priority.INFO, "info", info, 0.0, False)
    m.render(80, 0.0)
    m.submit(Priority.URGENT, "urgent", urgent, 0.0, True)
    out = m.render(80, 0.0)
    assert out[0, 0] == pytest.approx(0.5 * math.cos(math.pi / 4), rel=1e-3)
    # after the urgent clip the interrupted info clip is gone
    m.render(200, 0.0)
    assert not m.busy()
    m.set_beep(0.2, 1.0)
    blocks = [m.render(80, 0.0) for _ in range(100)]    # 1 s in 10 ms callbacks
    loud = [np.abs(b[:, 1]).max() > 0.01 for b in blocks]
    onsets = sum(1 for a, b in zip([False] + loud, loud) if b and not a)
    assert onsets == 5                                   # one beep every 0.2 s
    assert max(np.abs(b[:, 0]).max() for b in blocks) < 1e-6   # panned fully right


# --- whole pipeline in the simulator -------------------------------------------------------

@pytest.mark.parametrize("name", list(scenarios()))
def test_scenario(name):
    passed, audio = run_scenario(name, echo=False)
    assert passed, audio.events


def test_fast_mover_is_described_by_arrival_time():
    eng = AlertEngine(Config())
    bike = Obstacle("camera", "bicycle", 2.5, 0.0, True, track_id=5)
    bike.closing_mps, bike.ttc_s = 5.0, 0.5
    assert eng.distance_words(bike) == "very close"
    walker = Obstacle("camera", "person", 2.5, 0.0, True, track_id=6)
    walker.closing_mps, walker.ttc_s = 1.0, 2.5
    assert eng.distance_words(walker) == "far"


# --- forehead-height obstacles (awning) ---------------------------------------------

@pytest.mark.parametrize("mode", ["geometry", "hailo"])
def test_awning_gets_stop_before_contact_in_both_depth_modes(mode):
    from soundvision.config import load_config
    for seed in (1, 2, 3):
        passed, audio = run_scenario("awning", cfg=load_config(None, {"depth": {"mode": mode}}),
                                     echo=False, seed=seed)
        assert passed, audio.events
        stops = [t for t, kind, _ in audio.events if kind == "URGENT"]
        # the user (speed 0.8 m/s) reaches it at (4.5 - 0.15) / 0.8 = 5.4 s
        assert stops and stops[0] < 5.0


def _builder(cfg=None):
    from soundvision.perception import SceneBuilder
    cfg = cfg or Config()
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    return SceneBuilder(cfg, GroundModel(cam, cfg.mount.camera_height_m), (cam.height, cam.width))


def _walk_in(b, start=1.6, end=1.0, speed=0.8, t0=0.0, dt=0.1):
    t, d = t0, start
    while d > end:
        b.ultrasonic_obstacles(d, t)
        t, d = t + dt, d - speed * dt
    return t


def test_ultrasonic_obstacle_is_held_after_it_leaves_the_beam():
    b = _builder()
    t = _walk_in(b)
    held = b.ultrasonic_obstacles(None, t + 0.3)       # the beam passed under it
    assert len(held) == 1
    o = held[0]
    assert o.forward_m == pytest.approx(1.0 - 0.8 * 0.3 - 0.8 * 0.1, abs=0.12)
    assert o.held and o.closing_mps == pytest.approx(0.8, abs=0.1) and o.ttc_s < 1.5
    # it gets "stop" before the user reaches it
    eng = AlertEngine(Config())
    texts = []
    for k in range(10):
        now = t + 0.3 + 0.1 * k
        texts += [a.text for a in eng.update(scene(b.ultrasonic_obstacles(None, now)),
                                             SystemStatus(), [], now)[0]]
    assert "stop" in texts
    # and is forgotten after hold_s
    assert b.ultrasonic_obstacles(None, t + Config().ultrasonic.hold_s + 0.2) == []


def test_ultrasonic_obstacle_not_held_when_it_was_not_closing():
    b = _builder()
    for k in range(10):
        b.ultrasonic_obstacles(1.2, 0.1 * k)            # standing still
    assert b.ultrasonic_obstacles(None, 1.1) == []


def test_held_ultrasonic_obstacle_dropped_when_depth_sees_a_clear_corridor():
    b = _builder()
    t = _walk_in(b)
    assert b.ultrasonic_obstacles(None, t + 0.2, clear_to_m=1.0)       # depth sees it
    assert b.ultrasonic_obstacles(None, t + 0.3, clear_to_m=5.0) == []  # depth: clear
    assert b.ultrasonic_obstacles(None, t + 0.4) == []                  # stays forgotten


def test_held_obstacle_kept_when_something_further_away_enters_the_beam():
    b = _builder()
    t = _walk_in(b)
    out = b.ultrasonic_obstacles(1.6, t + 0.2)            # a wall behind it
    assert sorted(round(o.forward_m, 1) for o in out)[0] < 1.0 and len(out) == 2


def test_depth_corridor_obstacle_gets_a_closing_speed():
    b = _builder()
    for k in range(10):
        o = Obstacle("depth", "obstacle", 2.0 - 0.08 * k, 0.0, True, height_band="head")
        b.depth_closing(o, 0.1 * k)
    assert o.closing_mps == pytest.approx(0.8, abs=0.05)
    assert o.ttc_s == pytest.approx(o.forward_m / o.closing_mps)
    # a jump to something else starts afresh
    o2 = Obstacle("depth", "obstacle", 4.0, 0.0, True)
    b.depth_closing(o2, 1.0)
    assert o2.closing_mps == 0.0
