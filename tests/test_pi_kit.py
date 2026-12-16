"""The first-day-on-the-Pi checks (tools/check_hardware.py soak / lights /
distance / radar --log, tools/radar_report.py) run on a laptop with fakes."""
import csv
import math
import sys
from pathlib import Path

import numpy as np
import pytest

from soundvision.config import load_config
from soundvision.geometry import CameraModel, GroundModel
from soundvision.types import Pose

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))


def _ground(cfg, pitch_deg=16.0, height=None):
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    g = GroundModel(cam, height if height is not None else cfg.mount.camera_height_m)
    g.set_pose(Pose(math.radians(pitch_deg), 0.0, from_imu=True))
    return g


# ---- distance lines -------------------------------------------------------

def test_distance_lines_are_drawn_where_the_floor_is_at_that_distance():
    from soundvision.distancecheck import draw, line_table
    cfg = load_config(None)
    g = _ground(cfg)
    blank = np.zeros((cfg.camera.height, cfg.camera.width, 3), np.uint8)
    img = draw(blank, g)
    rows = [r for r in line_table(g) if r.visible]
    assert len(rows) >= 4
    for r in rows:
        band = img[int(r.row) - 2:int(r.row) + 3, :, :]
        yellow = (band[:, :, 1] > 150) & (band[:, :, 2] > 150) & (band[:, :, 0] < 100)
        assert yellow.any(axis=0).sum() > 40, f"{r.distance_m} m line missing"
    # further lines sit higher in the picture and have less room for error
    assert all(a.row > b.row for a, b in zip(rows, rows[1:]))
    assert all(a.tolerance_px > b.tolerance_px for a, b in zip(rows, rows[1:]))


def test_a_ten_percent_height_error_puts_the_tape_at_the_near_tick():
    from soundvision.distancecheck import TOLERANCE, line_table
    cfg = load_config(None)
    truth = _ground(cfg, height=cfg.mount.camera_height_m * (1 + TOLERANCE))
    believed = _ground(cfg)
    for d in (2.0, 3.0, 4.0):
        tape_row = truth.project([d], [0.0], [0.0])[1][0]       # where the real tape shows
        line = next(r for r in line_table(believed) if r.distance_m == d)
        # camera really 10 % higher: the tape shows where the device thinks
        # d / 1.1 is, just inside the near tick (0.9 d) - so the check catches it
        near_row = believed.project([d / (1 + TOLERANCE)], [0.0], [0.0])[1][0]
        assert tape_row == pytest.approx(near_row, abs=1.0)
        assert line.row < tape_row <= line.row_near + 0.5


def test_distance_check_saves_the_picture(tmp_path):
    import check_hardware as ch
    from soundvision.fakes import write_sim_video
    video = write_sim_video(tmp_path / "walk.avi", "approach_person", seconds=0.5)
    out = tmp_path / "distance_check.jpg"
    ch.main(["system", "--video", video, "--config", "none"])   # sets cfg for the laptop
    assert ch.check_distance(out=str(out), pose=Pose(math.radians(16), 0.0, True))
    assert out.exists() and out.stat().st_size > 1000


# ---- soak -----------------------------------------------------------------

def _rows(free, temp=50.0, thr=0, fps=10.0, n=4):
    from soundvision.soak import SoakLogger
    log = SoakLogger(Path("unused.csv"), readers={
        "free_mb": lambda: free, "soundvision_mb": lambda: 300.0, "zram_used_mb": lambda: 20.0,
        "temp_c": lambda: temp, "throttled": lambda: thr})
    return [log.sample(5.0 * i, fps) for i in range(n)]


def test_soak_passes_a_healthy_run_and_fails_low_memory_heat_and_under_voltage():
    from soundvision.soak import verdict
    cfg = load_config(None)
    ok, lines = verdict(_rows(free=400.0), cfg)
    assert ok, lines
    ok, lines = verdict(_rows(free=cfg.monitors.mem_warn_mb - 10), cfg)
    assert not ok and any("lowest free memory" in l and l.startswith("FAIL") for l in lines)
    ok, lines = verdict(_rows(free=400.0, temp=cfg.monitors.temp_warn_c + 2), cfg)
    assert not ok and any("temperature" in l for l in lines)
    ok, lines = verdict(_rows(free=400.0, thr=0x50000), cfg)      # under-voltage since boot
    assert not ok and any("UNDER-VOLTAGE" in l for l in lines)


def test_soak_on_a_laptop_writes_rows_and_passes(tmp_path, monkeypatch):
    import check_hardware as ch
    from soundvision.audio import RecordingAudio
    from soundvision.fakes import write_sim_video
    from soundvision.soak import SoakLogger
    video = write_sim_video(tmp_path / "walk.avi", "approach_person", seconds=4.0)
    ch.main(["system", "--video", video, "--config", "none"])
    ch.cfg.system.log_dir = str(tmp_path)
    made = []
    real = SoakLogger.__init__

    def spy(self, *a, **kw):
        real(self, *a, **kw)
        self.readers["temp_c"] = lambda: 45.0
        made.append(self)
    monkeypatch.setattr(SoakLogger, "__init__", spy)
    assert ch.check_soak(minutes=3.0 / 60, every_s=0.5, audio=RecordingAudio())
    rows = list(csv.DictReader(open(made[0].path)))
    assert len(rows) >= 2 and rows[0]["free_mb"] and rows[0]["fps"]


# ---- light zoom -----------------------------------------------------------

def test_light_zoom_finds_a_far_light_earlier_and_never_says_a_wrong_colour():
    from soundvision.lightcheck import far_light_walk
    off = far_light_walk(zoom=False, start_m=35.0, seed=1)
    on = far_light_walk(zoom=True, start_m=35.0, seed=1)
    assert on["first_seen_m"] > off["first_seen_m"] + 3.0
    for r in (off, on):
        assert not any(p.startswith("traffic light green") for p in r["said"])  # it is red


def test_live_light_check_on_a_video(tmp_path):
    import check_hardware as ch
    from soundvision.fakes import SizeLimitedLightDetector, write_sim_video
    video = write_sim_video(tmp_path / "light.avi", "traffic_light", seconds=1.5)
    ch.main(["system", "--video", video, "--config", "none"])
    from soundvision.capture import make_camera
    cam = make_camera(ch.cfg.camera).start()
    out = tmp_path / "zoom.jpg"
    r = ch.check_lights(5.0, detector=SizeLimitedLightDetector(), camera=cam,
                        pose=Pose(math.radians(16), 0.0, True), out=str(out))
    cam.stop()
    assert r and r["frames"] > 5
    assert r["lights_with_zoom"] >= r["lights_without_zoom"]
    assert r["fps_without_zoom"] > 0 and r["fps_with_zoom"] > 0


# ---- radar log and report -------------------------------------------------

def test_radar_log_and_report_find_range_gaps_and_ghosts(tmp_path):
    from soundvision.config import RadarConfig
    from soundvision.fakes import FakeRadarStream
    from soundvision.radarlog import RadarLogger, analyse, read_log
    from soundvision.sensors.radar import Radar
    path = tmp_path / "radar.csv"
    radar = Radar(RadarConfig(), clock=lambda: 0.0)
    log = RadarLogger(path)
    radar.listeners.append(log)
    fake = FakeRadarStream(radar, period_s=20.0, range_m=7.0, seed=3)
    t = 0.0
    while t < 20.0:
        if not 12.0 <= t < 13.5:                 # the sensor goes quiet for 1.5 s
            fake.feed_at(t)
        t += 0.1
    log.close()
    rows = list(csv.reader(open(path)))
    assert rows[0][:3] == ["time_s", "slot", "x_m"]
    rep = analyse(read_log(path))
    assert rep.farthest_m == pytest.approx(7.0, abs=0.5)
    assert any(g[1] >= 1.4 for g in rep.report_gaps)
    assert rep.ghosts, "the fake adds one-report ghosts"
    text = "\n".join(rep.lines())
    assert "FARTHEST" in text and "SHORT-LIVED" in text


def test_radar_report_tool_and_radar_check_with_a_log(tmp_path, capsys):
    import check_hardware as ch
    import radar_report
    ch.main(["system", "--laptop", "--config", "none"])
    path = tmp_path / "r.csv"
    assert ch.check_radar(2.0, str(path), fake=True)
    assert path.exists()
    assert radar_report.main([str(path)]) == 0
    assert "FARTHEST" in capsys.readouterr().out


# ---- laptop video size ------------------------------------------------------

def test_laptop_video_keeps_its_own_size_and_is_not_rotated(tmp_path):
    from soundvision.config import laptop_overrides
    from soundvision.fakes import write_sim_video
    video = write_sim_video(tmp_path / "v.avi", "approach_person", seconds=0.3)
    cfg = load_config(None, laptop_overrides(video))
    assert (cfg.camera.width, cfg.camera.height) == (360, 640)
    assert cfg.camera.rotate_deg == 0 and cfg.camera.source == video
