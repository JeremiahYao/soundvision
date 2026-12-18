"""The timing tool (soundvision/timing.py, tools/time_pipeline.py): timing on
changes nothing, the numbers add up, the summary maths is right, and the tool
runs without hardware."""
import csv
import importlib
import math
import sys
import time
from pathlib import Path

import numpy as np
import pytest

from soundvision.timing import COLUMNS, STEP_STAGES, StageTimer

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import time_pipeline as tp  # noqa: E402

SIM = {"detector": {"backend": "sim"}, "imu": {"enabled": False}, "buttons": {"enabled": False}}


# The simulator app's tests import the soundvision modules afresh (simapp.py,
# "Reload code"), so look them up each time instead of holding on to old ones.
def _mod(name):
    return importlib.import_module(name)


def _timer():
    return _mod("soundvision.timing").TIMER


def run_scenario(*a, **kw):
    return _mod("soundvision.app").run_scenario(*a, **kw)


def load_config(*a, **kw):
    return _mod("soundvision.config").load_config(*a, **kw)


def parse_args(*a, **kw):
    return _mod("soundvision.app").parse_args(*a, **kw)


@pytest.fixture(autouse=True)
def timer_off():
    _timer().stop()
    yield
    _timer().stop()


def _walk(name, mode, on):
    cfg = load_config(None, dict(SIM, depth={"mode": mode}))
    seen = []

    def each(world, pipe, frame, res, audio):
        seen.append([(o.source, round(o.forward_m, 9), round(o.lateral_m, 9)) for o in res.scene.obstacles])

    timer = _timer()
    timer.rows = []
    if on:
        timer.start()
    try:
        passed, audio = run_scenario(name, cfg, echo=False, on_frame=each)
    finally:
        rows = list(timer.rows)
        timer.stop()
    return audio.events, seen, rows


@pytest.mark.parametrize("name,mode", [("approach_person", "geometry"), ("awning", "geometry"),
                                       ("awning", "hailo"), ("traffic_light", "geometry")])
def test_timing_on_changes_no_alert_time_or_distance(name, mode):
    events_off, dist_off, rows_off = _walk(name, mode, on=False)
    events_on, dist_on, rows_on = _walk(name, mode, on=True)
    assert rows_off == [] and len(rows_on) > 10
    assert any(kind in ("URGENT", "WARNING", "INFO") for _, kind, _ in events_off)   # it does say things
    assert events_on == events_off
    assert dist_on == dist_off


def test_stage_times_add_up_to_no_more_than_the_step():
    _, _, rows = _walk("awning", "hailo", on=True)
    for r in rows:
        stages = sum(r[s + "_ms"] for s in STEP_STAGES)
        assert stages <= r["step_ms"] + 1e-6
        assert r["other_ms"] == pytest.approx(r["step_ms"] - stages, abs=1e-6)
        assert all(r[s + "_ms"] >= 0 for s in STEP_STAGES)
    # hailo mode in the simulator: the depth map comes ready-made, so only the
    # after-processing runs (no prep, no chip)
    assert sum(r["depth_post_ms"] for r in rows) > 0
    assert sum(r["depth_chip_ms"] + r["detector_chip_ms"] for r in rows) == 0


def test_off_costs_nothing_and_records_nothing():
    t = StageTimer()
    assert t.stage("tracker") is t.stage("scene")           # one shared do-nothing object
    assert t.sub("chip") is t.group("zoom")
    t.begin_step()
    with t.stage("tracker"):
        pass
    t.end_step(0.0, True)
    assert t.rows == []
    n = 20000
    t0 = time.perf_counter()
    for _ in range(n):
        with t.stage("tracker"):
            pass
    assert (time.perf_counter() - t0) / n < 5e-6            # a few tenths of a microsecond


def test_on_costs_under_half_a_millisecond_a_frame():
    t = StageTimer().start()
    n = 500
    t0 = time.perf_counter()
    for _ in range(n):
        t.begin_step()
        for s in STEP_STAGES:
            with t.stage(s):
                pass
        t.end_step(0.0, True)
    assert (time.perf_counter() - t0) / n < 0.5e-3
    assert len(t.rows) == n


class _FakeHailo:
    input_shape = (64, 64, 3)
    output_names = ["nms"]

    def infer(self, img):
        time.sleep(0.005)
        return {"nms": [[np.array([[0.1, 0.2, 0.5, 0.6, 0.9]], np.float32)] + [np.zeros((0, 5))] * 79]}


def _hailo_detector():
    HailoDetector = _mod("soundvision.detector").HailoDetector
    det = HailoDetector.__new__(HailoDetector)
    det.cfg = load_config(None).detector
    det.model = _FakeHailo()
    det.out_name = "nms"
    return det


def test_the_detector_is_split_into_prep_chip_and_after_processing():
    det = _hailo_detector()
    frame = np.zeros((128, 96, 3), np.uint8)
    off = det.detect(frame)
    t = _timer().start()
    t.begin_step()
    with t.group("detector"):
        on = det.detect(frame)
    with t.group("zoom"):
        det.detect(frame)
    t.end_step(0.0, True)
    r = t.rows[0]
    assert on == off and len(on) == 1
    for g in ("detector", "zoom"):
        assert r[g + "_chip_ms"] >= 5.0
        assert 0 < r[g + "_prep_ms"] < r[g + "_chip_ms"]
        assert r[g + "_post_ms"] > 0


def test_csv_has_the_expected_columns(tmp_path):
    sink = tp.CsvRows(tmp_path / "frames.csv", warmup=2)
    t = StageTimer().start(keep_rows=False, on_row=sink)
    for i in range(5):
        t.camera(0.001, 0.002)
        t.begin_step()
        with t.stage("tracker"):
            pass
        t.end_step(float(i), True, 3)
    sink.close()
    with open(tmp_path / "frames.csv") as f:
        rows = list(csv.reader(f))
    assert rows[0] == COLUMNS
    assert len(rows) == 1 + 3                                # 2 warm-up frames left out
    assert "detector_chip_ms" in COLUMNS and "frame_age_ms" in COLUMNS and "loop_ms" in COLUMNS
    back = tp.read_csv(tmp_path / "frames.csv")
    assert back[0]["frame_age_ms"] == pytest.approx(2.0) and back[0]["detections"] == 3


def _made_up(tmp_path):
    """Four frames: 100 ms apart, step 60 ms (chip 30, prep 10, post 5, scene
    10, rest 5), 40 ms waiting for the camera, frames 20 ms old."""
    rows = []
    for i, scene in enumerate([10.0, 10.0, 10.0, 10.0]):
        r = {c: 0.0 for c in COLUMNS}
        r.update(frame=i, t_s=i * 0.1, frame_age_ms=20.0, wait_camera_ms=40.0, loop_ms=100.0,
                 step_ms=60.0, detector_prep_ms=10.0, detector_chip_ms=30.0, detector_post_ms=5.0,
                 scene_ms=scene, other_ms=5.0, detections=1)
        rows.append(r)
    rows[3]["loop_ms"] = 200.0                              # one slow frame
    rows[3]["frame_age_ms"] = 600.0
    path = tmp_path / "made_up.csv"
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        for r in rows:
            w.writerow([r[c] for c in COLUMNS])
    return path


def test_the_summary_maths_on_a_made_up_csv(tmp_path):
    rows = tp.read_csv(_made_up(tmp_path))
    a = tp.analyse(rows, camera_fps=None)
    st = a["stats"]
    assert st["loop"]["mean"] == pytest.approx(125.0)
    assert st["loop"]["median"] == pytest.approx(100.0)
    assert st["loop"]["p95"] == pytest.approx(np.percentile([100, 100, 100, 200], 95))
    assert st["loop"]["max"] == 200.0
    assert a["fps"] == pytest.approx(8.0)
    assert a["fps_worst_1pct"] == pytest.approx(1000.0 / np.percentile([100, 100, 100, 200], 99))
    assert a["chip_ms"] == pytest.approx(30.0)
    # Python: the step without the chip (30 ms) + the loop outside the step
    # and the camera wait (125 - 60 - 40 = 25 ms)
    assert a["outside_ms"] == pytest.approx(25.0)
    assert a["python_ms"] == pytest.approx(55.0)
    assert a["python_pct"] == pytest.approx(44.0)
    assert a["fps_no_python"] == pytest.approx(1000.0 / (125.0 - 55.0 - 40.0))
    assert st["photo_to_sound"]["mean"] == pytest.approx((80 * 3 + 660) / 4)
    capped = tp.analyse(rows, camera_fps=30.0)              # the camera can't go faster than 30 fps
    assert capped["capped_by_camera"] and capped["fps_no_python"] == pytest.approx(30.0)

    text = tp.summary_markdown(rows, {"computer": "test"}, camera_fps=None)
    assert "Python code takes 44% of each frame. Even an infinitely fast C++ rewrite could save " \
           "at most 55.0 ms per frame (from 8.0 fps to 33.3 fps)." in text
    assert "below the 10 fps design target" in text
    assert "over the 500 ms design target" in text
    assert "not** included" in text                          # sound card / headphone delay
    assert "python -m soundvision --sim all --fps 8.0" in text
    assert "| Detector: AI chip * | 30.0 | 30.0 | 30.0 | 30.0 | 24.0 |" in text


def test_compare_two_runs(tmp_path):
    p = _made_up(tmp_path)
    text = tp.compare(str(p), str(p))
    assert "| Detector: AI chip | 30.0 | 30.0 | +0.0 | +0% |" in text
    assert "Frames per second (average) | 8.0 | 8.0" in text


def test_sim_fps_flag():
    assert parse_args(["--sim", "all"]).fps is None
    assert parse_args(["--sim", "all", "--fps", "12.3"]).fps == 12.3
    counts = []
    for fps in (None, 7.5):
        n = [0]
        run_scenario("awning", load_config(None, SIM), fps=fps, echo=False,
                     on_frame=lambda *a: n.__setitem__(0, n[0] + 1))
        counts.append(n[0])
    assert counts[1] == pytest.approx(counts[0] * 7.5 / 15.0, abs=2)


def test_the_tool_runs_end_to_end_without_hardware(tmp_path):
    RecordingAudio = _mod("soundvision.audio.system").RecordingAudio
    NullDetector = _mod("soundvision.detector").NullDetector
    write_sim_video = _mod("soundvision.fakes").write_sim_video
    video = write_sim_video(str(tmp_path / "walk.avi"), "approach_person", seconds=2.0)
    code = tp.main(["--laptop", "--video", video, "--seconds", "2", "--out", str(tmp_path / "out"),
                    "--config", "none"], audio=RecordingAudio(), detector=NullDetector())
    assert code == 0
    assert not _timer().on
    folder, = (tmp_path / "out").iterdir()
    rows = tp.read_csv(folder / "frames.csv")
    assert len(rows) > 10
    assert all(not math.isnan(r["loop_ms"]) for r in rows)
    text = (folder / "summary.md").read_text()
    assert "Python code takes" in text and "--sim all --fps" in text
    assert "git_commit" in text and "cpu_temp_start_c" in text and "depth_mode: geometry" in text
    assert (folder / "config_used.json").exists()
