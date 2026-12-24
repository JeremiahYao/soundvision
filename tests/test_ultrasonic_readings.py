"""Every ultrasonic reading is used, not only the newest one per frame.

The A02YYUW sends about 10 readings a second. Below 10 frames a second more
than one arrives between two frames; each is used, at its own time, for the
distance history, the closing speed and the hold (docs/ultrasonic_readings_progress.md)."""
import copy
import math
from pathlib import Path

import numpy as np
import pytest

from soundvision.app import run_scenario
from soundvision.audio import RecordingAudio
from soundvision.config import load_config
from soundvision.detector import NullDetector
from soundvision.exitcheck import classify_exit
from soundvision.fakes import a02_frame
from soundvision.geometry import CameraModel
from soundvision.perception import SceneBuilder
from soundvision.pipeline import Pipeline
from soundvision.sensors.imu import PoseSource
from soundvision.sensors.radar import Radar, RadarTarget, encode_frame
from soundvision.sensors.ultrasonic import Ultrasonic
from soundvision.sim import Scenario, SimObject, SimSpecs, SimWorld, scenarios
from soundvision.types import Pose

PITCH = math.radians(16.0)
ROOT = Path(__file__).resolve().parents[1]


def _pipe():
    cfg = load_config(None, {"system": {"log_alerts": False}})
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    clock = {"t": 0.0}
    us = Ultrasonic(cfg.ultrasonic, clock=lambda: clock["t"])
    pipe = Pipeline(cfg, cam, NullDetector(), RecordingAudio(), PoseSource(cfg.mount, None), 0.0,
                    ultrasonic=us, read_hw=False)
    frame = np.full((cfg.camera.height, cfg.camera.width, 3), 120, np.uint8)
    return cfg, pipe, us, clock, frame


def _spy(builder):
    """Record the time of every reading the ultrasonic tracking is given."""
    seen = []
    orig = builder.ultrasonic_obstacle

    def spy(metres, now, reading_t=None):
        if metres is not None:
            seen.append(reading_t)
        return orig(metres, now, reading_t)
    builder.ultrasonic_obstacle = spy
    return seen


def _run(pipe, us, clock, frame, readings, frame_dt, until):
    """Push (time, metres) readings at their times, step the pipeline every
    frame_dt s. Returns the step results."""
    out, i, t = [], 0, 0.0
    while t <= until + 1e-9:
        while i < len(readings) and readings[i][0] <= t + 1e-9:
            us.push(readings[i][1], t=readings[i][0])
            i += 1
        clock["t"] = t
        out.append(pipe.step(frame, t))
        t += frame_dt
    return out


# --- several readings within one frame ----------------------------------------------

def test_every_reading_between_two_frames_is_used():
    cfg, pipe, us, clock, frame = _pipe()
    seen = _spy(pipe.builder)
    # something 1.5 m ahead, closing at 0.8 m/s; readings every 0.1 s, frames
    # every 0.3 s (3.3 fps): three readings per frame
    readings = [(round(0.1 * k, 3), 1.5 - 0.08 * k) for k in range(10)]
    _run(pipe, us, clock, frame, readings, 0.3, 0.9)
    used = sorted(set(round(t, 3) for t in seen))
    assert used == [t for t, _ in readings]       # each one, none skipped


def test_readings_between_gives_only_those_after_the_last_frame_and_before_the_newest():
    cfg = load_config(None)
    us = Ultrasonic(cfg.ultrasonic)
    for k in range(6):
        us.push(1.0 + k, t=0.1 * k)
    got = us.readings_between(0.1, 0.5)
    assert [round(t, 3) for t, _ in got] == [0.2, 0.3, 0.4]
    assert us.readings_between(None, 0.5) == [] and us.readings_between(0.1, None) == []


# --- duplicate and out-of-order times -----------------------------------------------

def test_a_duplicate_or_out_of_order_reading_is_dropped():
    cfg = load_config(None)
    us = Ultrasonic(cfg.ultrasonic)
    heard = []
    us.listeners.append(lambda t, m: heard.append(t))
    assert us.push(1.2, t=1.0)
    assert not us.push(1.1, t=1.0)                # same time again
    assert not us.push(1.3, t=0.9)                # older than the newest
    assert us.push(1.0, t=1.1)
    assert us.history() == [(1.0, 1.2), (1.1, 1.0)]
    assert heard == [1.0, 1.1]                    # recordings get each reading once


def test_readings_that_arrive_in_one_chunk_get_their_own_times():
    cfg = load_config(None)
    clock = {"t": 5.0}
    us = Ultrasonic(cfg.ultrasonic, clock=lambda: clock["t"])
    us._on_bytes(a02_frame(1500) + a02_frame(1420) + a02_frame(1340))
    ts = [round(t, 3) for t, _ in us.history()]
    assert ts == [4.8, 4.9, 5.0]                  # 0.1 s apart, the newest now
    assert [m for _, m in us.history()] == [1.5, 1.42, 1.34]


def test_the_scene_builder_skips_used_duplicate_and_out_of_order_readings():
    cfg = load_config(None)
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    from soundvision.geometry import GroundModel
    g = GroundModel(cam, cfg.mount.camera_height_m)
    pose = Pose(PITCH, 0.0, True)
    g.set_pose(pose)
    b = SceneBuilder(cfg, g, (cam.height, cam.width))
    seen = _spy(b)
    b.build(1.0, pose, [], None, None, 1.4, True, [], ultrasonic_t=1.0)
    # 0.8 is older than what was used; 1.1 twice; 1.3 is out of order; 1.4 is
    # the newest itself and comes once, below
    b.build(1.4, pose, [], None, None, 1.1, True, [],
            ultrasonic_t=1.4, ultrasonic_earlier=[(1.3, 1.2), (0.8, 1.6), (1.1, 1.35), (1.1, 1.35),
                                                   (1.2, 1.3), (1.4, 1.1)])
    assert [round(t, 3) for t in seen] == [1.0, 1.1, 1.2, 1.3, 1.4]


def test_radar_drops_a_duplicate_or_out_of_order_report_and_spreads_a_chunk():
    cfg = load_config(None)
    r = Radar(cfg.radar)
    tg = [RadarTarget(x_mm=0, y_mm=3000, speed_cms=0, resolution_mm=360)]
    assert r.push(tg, t=1.0)
    assert not r.push(tg, t=1.0) and not r.push(tg, t=0.95)
    (tr,) = r._tracks.values()
    assert tr.points == 1
    clock = {"t": 9.0}
    r2 = Radar(cfg.radar, clock=lambda: clock["t"])
    times = []
    r2.listeners.append(lambda t, targets: times.append(round(t, 3)))
    r2._on_bytes(encode_frame([(0, 3000, 0)]) + encode_frame([(0, 2900, 0)]))
    assert times == [8.9, 9.0]


# --- closing speed with readings between frames ---------------------------------------

def test_closing_speed_uses_the_readings_between_frames():
    cfg, pipe, us, clock, frame = _pipe()
    # closing at 1.0 m/s from 1.5 m; frames every 0.2 s (5 fps)
    readings = [(round(0.1 * k, 3), 1.5 - 0.1 * k) for k in range(5)]
    res = _run(pipe, us, clock, frame, readings, 0.2, 0.4)
    (o,) = [o for o in res[-1].scene.obstacles if o.source == "ultrasonic"]
    assert o.closing_mps == pytest.approx(1.0, abs=0.05)
    assert o.forward_m == pytest.approx(1.1, abs=0.03)
    assert [round(t, 3) for t, _ in pipe.builder._us_history] == [0.0, 0.1, 0.2, 0.3, 0.4]


def test_two_readings_in_one_frame_are_enough_to_hold_an_awning():
    """At 6.9 fps an awning just above head height echoes for only two
    readings, both between the same two frames. Using only the newest gave
    no closing speed, so no hold and no "stop"."""
    cfg, pipe, us, clock, frame = _pipe()
    ground = us.ground_echo_m(math.radians(cfg.mount.nominal_pitch_deg), cfg.mount.camera_height_m)
    readings = [(round(0.1 * k, 3), ground) for k in range(10)]
    readings[6] = (0.6, 1.30)                     # the awning edge, closing at 0.8 m/s
    readings[7] = (0.7, 1.22)
    dt = 1 / 6.9

    def held_after(p, u, c):
        res = _run(p, u, c, frame, readings, dt, 0.9)   # last frame 0.870 s: echo lost at 0.8
        return [o for o in res[-1].scene.obstacles if o.source == "ultrasonic" and o.held]

    # both awning readings fall between the frames at 0.580 and 0.725 s
    assert int(0.6 / dt) == int(0.7 / dt) == 4
    held = held_after(pipe, us, clock)
    assert held and held[0].closing_mps >= cfg.ultrasonic.hold_min_walk_mps

    cfg, pipe, us, clock, frame = _pipe()
    us.readings_between = lambda a, b: []         # the old way: newest only
    assert held_after(pipe, us, clock) == []


# --- the simulator sends each reading at its own time -------------------------------

def _world(fps):
    cfg = load_config(None)
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    sc = copy.deepcopy(scenarios()["awning_high"])
    specs = SimSpecs.from_config(cfg)
    specs.process_fps = fps
    return SimWorld(sc, cfg, cam, specs=specs)


def test_the_simulated_sensor_reads_ten_times_a_second_whatever_the_frame_rate():
    for fps in (6.9, 15.0):
        w, plain = _world(fps), _world(fps)
        times = []
        for _ in range(int(2.0 * fps)):
            w.step(1 / fps)
            plain.step(1 / fps)
            times += [t for t, _ in w.ultrasonic_readings()]
        assert len(times) == pytest.approx(10 * w.t, abs=1.5)
        assert all(abs(t * 10 - round(t * 10)) < 1e-6 for t in times)     # every 0.1 s
        assert times == sorted(times) and len(set(times)) == len(times)
        # taking the readings (winding the world back) leaves it exactly as it was
        assert w.t == plain.t and w.travelled == plain.travelled
        assert [(o.forward, o.lateral) for o in w.sc.objects] == \
            [(o.forward, o.lateral) for o in plain.sc.objects]


def test_a_reading_between_frames_sees_the_world_as_it_was_then():
    cfg = load_config(None)
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    wall = SimObject(None, 2.0, 0.0, width=3.0, height=2.5)
    w = SimWorld(Scenario("t", "", 2.0, user_speed=1.0, objects=[wall]), cfg, cam)
    w.step(0.25)                                  # readings due at 0.0, 0.1 and 0.2 s
    got = w.ultrasonic_readings()
    assert [round(t, 3) for t, _ in got] == [0.0, 0.1, 0.2]
    for t, m in got:
        assert m == pytest.approx(2.0 - t, abs=0.04)


def test_the_simulated_radar_sends_each_report_once():
    w = _world(15.0)
    times = []
    for _ in range(30):
        w.step(1 / 15)
        times += [t for t, _ in w.radar_reports()]
    assert len(times) == len(set(times)) == pytest.approx(10 * w.t, abs=1.5)


# --- the camera check on a lost echo, a little after the reading ----------------------

def _picture(objects):
    cfg = load_config(None)
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    w = SimWorld(Scenario("t", "", 1.0, user_speed=0.0, objects=list(objects)), cfg, cam)
    pose = Pose(PITCH, 0.0, True)
    frame = w.render(pose)
    w.ground.set_pose(pose)
    h = cfg.mount.camera_height_m - cfg.ultrasonic.below_camera_m
    top = math.radians(cfg.ultrasonic.half_beam_deg) - (PITCH + math.radians(cfg.ultrasonic.mount_pitch_deg))
    return frame, w.ground, h, top


def test_the_exit_check_allows_for_walking_since_the_lost_reading():
    # the echo was lost with the post's face 0.78 m ahead; the picture comes
    # 0.15 s later at 0.8 m/s, when it is 0.66 m ahead
    r = math.hypot(0.78, 0.425)
    frame, g, h, top = _picture([SimObject(None, 0.66, 0.5, width=0.15, height=2.5,
                                           colour=(140, 140, 135))])
    assert classify_exit(frame, g, r, h, top, walked_m=0.12).side


def test_walking_since_the_lost_reading_never_cancels_the_hold_under_an_awning():
    for walked in (0.0, 0.06, 0.12, 0.2, 0.3):
        frame, g, h, top = _picture([SimObject(None, 1.2 - walked, 0.0, width=1.2, height=0.4,
                                               bottom=1.62)])
        v = classify_exit(frame, g, math.hypot(1.2, 1.62 - h), h, top, walked_m=walked)
        assert not v.side, (walked, v)


# --- the scenarios at the Pi's slowest frame rate -------------------------------------

@pytest.mark.parametrize("name, stop", [("awning_high", True), ("doorway_frames", False)])
def test_scenarios_at_the_slowest_frame_rate(name, stop):
    for cfgname in (None, str(ROOT / "config.yaml")):
        cfg = load_config(cfgname, {"detector": {"backend": "sim"}, "imu": {"enabled": False},
                                    "buttons": {"enabled": False}})
        passed, audio = run_scenario(name, cfg, fps=6.9, echo=False)
        assert passed, audio.events
        assert any(kind == "URGENT" for _, kind, _ in audio.events) == stop
