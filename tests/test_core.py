import math

import numpy as np
import pytest

from soundvision.config import Config, load_config
from soundvision.geometry import CameraModel, GroundModel
from soundvision.hailo_runtime import parse_nms_by_class
from soundvision.sensors.imu import ComplementaryFilter, accel_angles, parse_axes
from soundvision.sensors.radar import LD2450Parser, Radar, RadarTarget, decode_sm16, encode_frame
from soundvision.sensors.ultrasonic import A02Parser, Ultrasonic
from soundvision.tracker import Tracker
from soundvision.types import Detection, Pose


def make_ground(pitch_deg=10.0, roll_deg=0.0, h=1.3):
    cam = CameraModel(640, 480, 120.0)
    g = GroundModel(cam, h)
    g.set_pose(Pose(math.radians(pitch_deg), math.radians(roll_deg)))
    return g


# --- geometry -------------------------------------------------------------

def test_camera_fov_matches_lens():
    cam = CameraModel(640, 480, 120.0)
    assert math.degrees(cam.vfov_rad) == pytest.approx(92.2, abs=0.5)
    assert math.degrees(cam.hfov_rad) == pytest.approx(108.4, abs=0.5)


@pytest.mark.parametrize("roll", [0.0, 8.0, -12.0])
def test_ground_roundtrip(roll):
    g = make_ground(12.0, roll)
    for fwd, lat in [(1.5, 0.0), (3.0, -0.8), (6.0, 1.2)]:
        u, v, ok = g.project(fwd, lat)
        assert ok
        f2, l2, valid = g.ground_point(u, v)
        assert valid
        assert float(f2) == pytest.approx(fwd, rel=1e-6)
        assert float(l2) == pytest.approx(lat, abs=1e-6)


def test_height_and_depth_roundtrip():
    g = make_ground(10.0)
    u, v, _ = g.project(4.0, 0.3, 1.6)
    h = g.height_at(u, v, 4.0)
    assert float(h) == pytest.approx(1.6, abs=1e-6)
    # camera depth of that point, then back
    p = g.pitch
    z = 4.0 * math.cos(p) + (1.3 - 1.6) * math.sin(p)
    f, l, hh = g.point_from_depth(u, v, z)
    assert (float(f), float(l), float(hh)) == pytest.approx((4.0, 0.3, 1.6), abs=1e-6)


def test_horizon_above_centre_when_looking_down():
    g = make_ground(10.0)
    assert g.horizon_v() < 240
    _, _, ok = g.ground_point(320, g.horizon_v() - 5)
    assert not ok


# --- ultrasonic -------------------------------------------------------------

def test_a02_parser_skips_garbage_and_bad_checksums():
    p = A02Parser()
    good = bytes([0xFF, 0x07, 0xD0, (0xFF + 0x07 + 0xD0) & 0xFF])  # 2000 mm
    bad = bytes([0xFF, 0x01, 0x02, 0x00])
    assert p.feed(b"\x12\x34" + bad + good[:2]) == []
    assert p.feed(good[2:] + good) == [2000, 2000]


def test_ultrasonic_ignores_ground_echo():
    cfg = Config().ultrasonic
    clock = {"t": 0.0}
    us = Ultrasonic(cfg, clock=lambda: clock["t"])
    echo = us.ground_echo_m(math.radians(10), 1.3)
    us.push(echo, t=0.0)
    assert us.obstacle_distance(0.0, math.radians(10), 1.3) is None
    us.push(1.2, t=0.1)
    assert us.obstacle_distance(0.1, math.radians(10), 1.3) == pytest.approx(1.2)
    assert us.obstacle_distance(1.0, math.radians(10), 1.3) is None  # stale


def test_ground_echo_uses_the_sensor_height_below_the_camera():
    cfg = Config().ultrasonic
    assert cfg.below_camera_m == pytest.approx(0.07)
    us = Ultrasonic(cfg)
    pitch = math.radians(16)
    angle = pitch + math.radians(cfg.mount_pitch_deg + cfg.half_beam_deg)
    assert us.ground_echo_m(pitch, 1.30) == pytest.approx((1.30 - 0.07) / math.sin(angle))
    # worn at 16 deg, aimed 5 deg above the camera: readings from about 1.6 m on are ignored
    assert us.ground_echo_m(pitch, 1.30) - cfg.ground_echo_margin_m == pytest.approx(1.62, abs=0.02)


def test_simulated_ground_echo_matches_the_filter():
    from soundvision.sim import Scenario, SimWorld
    c = Config()
    cam = CameraModel(c.camera.width, c.camera.height, c.camera.diag_fov_deg)
    w = SimWorld(Scenario("empty", "", 1.0, user_speed=0.0, pitch_deg=16.0), c, cam)
    w.specs.ultra_period_s = 0.0
    echo = Ultrasonic(c.ultrasonic).ground_echo_m(math.radians(16), c.mount.camera_height_m)
    assert w.ultrasonic() == pytest.approx(echo, abs=0.03)


# --- radar -------------------------------------------------------------------

def test_ld2450_decodes_documented_example():
    # From the protocol document: x=-782 mm, y=1713 mm, speed=-16 cm/s
    assert decode_sm16(0x0E, 0x03) == -782
    assert decode_sm16(0xB1, 0x86) == 1713
    assert decode_sm16(0x10, 0x00) == -16


def test_ld2450_parser_roundtrip_and_resync():
    p = LD2450Parser()
    frame = encode_frame([(-500, 3000, 120), (250, 1500, -40)])
    frames = p.feed(b"\x00\xAA\xFF" + frame[:10])
    assert frames == []
    frames = p.feed(frame[10:])
    assert len(frames) == 1
    t1, t2 = frames[0]
    assert (t1.x_mm, t1.y_mm, t1.speed_cms) == (-500, 3000, 120)
    assert (t2.x_mm, t2.y_mm) == (250, 1500)


def test_radar_reports_fast_approach_from_behind():
    cfg = Config().radar
    r = Radar(cfg, clock=lambda: 0.0)
    for i in range(10):
        t = i * 0.1
        r.push([RadarTarget(x_mm=200, y_mm=int((5.0 - 3.0 * t) * 1000), speed_cms=0, resolution_mm=0)], t=t)
    obs = r.approaching(0.9)
    assert len(obs) == 1
    assert obs[0].behind and obs[0].closing_mps == pytest.approx(3.0, rel=0.1)
    assert obs[0].lateral_m == pytest.approx(-0.2)  # sensor's right = user's left


def _tg(d, x=0.0):
    return [RadarTarget(x_mm=int(x * 1000), y_mm=int(d * 1000), speed_cms=0, resolution_mm=0)]


def test_radar_ignores_a_target_seen_in_only_two_reports():
    r = Radar(Config().radar)
    r.push(_tg(2.0), t=0.0)
    r.push(_tg(1.5), t=0.1)
    assert r.obstacles(0.1) == []


def test_radar_ignores_a_jumpy_ghost_that_seems_to_close_fast():
    # rain or leaves: four reports that jump about but drift closer. Without the
    # smoothness check this reads as something closing at ~4 m/s, 0.3 s away.
    r = Radar(Config().radar)
    for i, d in enumerate([2.3, 1.6, 2.2, 1.5, 1.9, 1.2]):
        r.push(_tg(d), t=0.1 * i)
    assert r.approaching(0.5) == [] and r.obstacles(0.5) == []


def test_radar_follows_a_7_mps_bicycle_and_warns():
    r = Radar(Config().radar)
    for i in range(8):
        r.push(_tg(6.0 - 0.7 * i, 0.3), t=0.1 * i)
    tracks = r.obstacles(0.7)
    assert len(tracks) == 1 and tracks[0].closing_mps == pytest.approx(7.0, rel=0.1)
    assert r.approaching(0.7)


# --- IMU --------------------------------------------------------------------

def test_accel_angles_signs():
    p = math.radians(15)
    pitch, roll = accel_angles(-math.sin(p), 0.0, -math.cos(p))
    assert pitch == pytest.approx(p) and roll == pytest.approx(0.0, abs=1e-9)
    r = math.radians(-10)
    pitch, roll = accel_angles(0.0, -math.sin(r), -math.cos(r))
    assert roll == pytest.approx(r)


def test_complementary_filter_follows_gyro_and_settles_to_accel():
    f = ComplementaryFilter(0.98)
    level = (0.0, 0.0, -1.0)
    f.update(level, (0, 0, 0), 0.01)
    # nose goes down at 20 deg/s for 0.5 s: gyro about the right axis is negative
    for _ in range(50):
        f.update(level, (0.0, math.radians(-20), 0.0), 0.01)
    assert math.degrees(f.pitch) > 5.0
    for _ in range(500):
        f.update(level, (0, 0, 0), 0.01)
    assert math.degrees(f.pitch) == pytest.approx(0.0, abs=0.5)


def test_parse_axes_rejects_mirror_images():
    assert parse_axes("x,-y,-z")
    with pytest.raises(ValueError):
        parse_axes("x,y,-z")
    with pytest.raises(ValueError):
        parse_axes("x,x,z")


# --- tracker ------------------------------------------------------------------

def test_tracker_keeps_ids_and_measures_closing_speed():
    tr = Tracker()
    for i in range(10):
        t = i * 0.1
        box = (300 - i, 200 - i, 340 + i, 300 + 2 * i)
        tracks = tr.update([Detection(box, 0.9, 0)], t)
        assert len(tracks) == 1
        tracks[0].add_position(t, 5.0 - 1.5 * t, 0.0, alpha=1.0)
    assert tracks[0].id == 1 and tracks[0].hits == 10
    assert tracks[0].closing_speed() == pytest.approx(1.5, rel=0.05)


def test_tracker_looming_ttc():
    tr = Tracker()
    t_hit = 2.0
    track = None
    for i in range(10):
        t = i * 0.05
        w = 100.0 * t_hit / (t_hit - t)   # width grows as 1/(time to impact)
        track = tr.update([Detection((300, 100, 300 + w, 400), 0.9, 0)], t)[0]
        track.add_width(t, w)
    assert track.looming_ttc() == pytest.approx(t_hit - 0.45, rel=0.15)


# --- Hailo output parsing ----------------------------------------------------------

def test_parse_nms_list_format():
    out = [[np.zeros((0, 5))] * 2 + [np.array([[0.1, 0.2, 0.5, 0.6, 0.9]])]]
    dets = parse_nms_by_class(out)
    assert dets == [(2, pytest.approx(0.9), (pytest.approx(0.2), pytest.approx(0.1),
                                              pytest.approx(0.6), pytest.approx(0.5)))]


def test_parse_nms_flat_format():
    flat = np.array([0, 1, 0.1, 0.2, 0.5, 0.6, 0.8, 0], dtype=np.float32)
    dets = parse_nms_by_class(flat[np.newaxis, :], num_classes_hint=3)
    assert len(dets) == 1 and dets[0][0] == 1 and dets[0][1] == pytest.approx(0.8)


# --- config -----------------------------------------------------------------------

def test_config_yaml_overrides(tmp_path):
    p = tmp_path / "config.yaml"
    p.write_text("mount:\n  camera_height_m: 1.2\nalerts:\n  distance_style: metres\nbogus: 1\n")
    cfg = load_config(str(p))
    assert cfg.mount.camera_height_m == 1.2
    assert cfg.alerts.distance_style == "metres"


def test_memory_monitor(tmp_path):
    from soundvision.config import Config
    from soundvision.monitors import Monitors, read_mem_available_mb
    f = tmp_path / "meminfo"
    f.write_text("MemTotal:  999424 kB\nMemFree: 1000 kB\nMemAvailable:   40960 kB\n")
    assert read_mem_available_mb(str(f)) == 40.0
    assert read_mem_available_mb(str(tmp_path / "missing")) is None
    cfg = Config()
    m = Monitors(cfg.monitors, cfg.mount, 0.0, read_hw=False)
    m.mem_mb = 40.0
    st = m.update(1.0, None, None)
    assert st.low_memory and any(e.key == "memory" for e in st.events)
    m.mem_mb = 400.0
    assert not m.update(2.0, None, None).low_memory


def test_voice_unloads_when_idle_and_reloads(tmp_path):
    import time
    import numpy as np
    from soundvision.audio.tts import SpeechCache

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

    sc = SpeechCache(48000, cache_dir=str(tmp_path), unload_idle_s=0.1)
    sc.backend = sc_voice = FakeVoice()
    assert sc.get("hello") is not None
    time.sleep(0.3)
    assert not sc_voice.loaded                      # freed after being idle
    assert sc.get("hello") is not None              # saved phrase: no reload needed
    assert not sc_voice.loaded
    assert sc.get("new words") is not None          # new phrase: loads again
    assert sc_voice.loads == 2
