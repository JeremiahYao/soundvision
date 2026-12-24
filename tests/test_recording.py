"""python -m soundvision --record / --replay, and tools/replay_to_test.py."""
import csv
import sys
from pathlib import Path

import pytest

from soundvision.config import load_config
from soundvision.recording import Recorder, Replay, copy_recording, record_sim

ROOT = Path(__file__).resolve().parents[1]


def _spoken(events):
    return [(t, k, x) for t, k, x in events if k in ("URGENT", "WARNING", "INFO", "SYSTEM")]


@pytest.mark.parametrize("scenario", ["glass_door", "approach_person", "rear_bicycle_fast", "person_passing"])
def test_a_replayed_walk_says_what_the_walk_said(tmp_path, scenario):
    sess = record_sim(scenario, tmp_path / "rec", seed=2)
    walk = _spoken(sess.audio.events)
    rp = Replay(tmp_path / "rec", load_config(None)).run()
    again = rp.spoken()
    assert walk, "the scenario should say something"
    assert [x for _, _, x in again] == [x for _, _, x in walk]
    # image checks (path clear needs a good picture) see the small 5 fps video,
    # so their timing can move by a step or two
    assert all(abs(a[0] - b[0]) <= 0.2 for a, b in zip(again, walk))
    rows = list(csv.DictReader(open(tmp_path / "rec" / "alerts.csv")))
    assert [r["text"] for r in rows] == [x for _, _, x in walk]


@pytest.mark.parametrize("mode", ["geometry", "hailo"])
@pytest.mark.parametrize("scenario,stop", [("post_beside_050", False), ("doorway_frames", False),
                                           ("awning", True), ("sign_narrow", True)])
def test_replay_keeps_the_ultrasonic_hold_decision(tmp_path, scenario, stop, mode):
    """The camera check on a lost echo (exitcheck.py) sees the small 5 fps
    recorded video on replay; it must still drop the hold for a post beside the
    path and keep it ("stop") for an awning or sign."""
    cfg = load_config(None, {"depth": {"mode": mode}})
    sess = record_sim(scenario, tmp_path / "rec", cfg)
    walk = [x for _, k, x in sess.audio.events if k == "URGENT"]
    rp = Replay(tmp_path / "rec", load_config(None, {"depth": {"mode": mode}})).run()
    again = [x for _, k, x in rp.spoken() if k == "URGENT"]
    assert ("stop" in walk) == stop
    assert ("stop" in again) == stop


def test_recording_is_small_and_low_frame_rate(tmp_path):
    sess = record_sim("clear_after_person", tmp_path / "rec")
    video = tmp_path / "rec" / "video.avi"
    import cv2
    cap = cv2.VideoCapture(str(video))
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    cap.release()
    assert (w, h) == (180, 320)
    assert abs(n - sess.world.t * 5) <= 2                      # 5 frames a second
    assert video.stat().st_size < 1e6
    for name in ("steps", "ultrasonic", "radar", "alerts"):
        assert (tmp_path / "rec" / f"{name}.csv").stat().st_size > 20


class _FakeLive:
    def __init__(self, sess):
        self.pipe, self.ultra, self.radar, self.start = sess.pipe, sess.ultra, sess.radar, 0.0


def test_recording_stops_at_its_size_limit_and_says_so(tmp_path):
    from soundvision.simsession import SimSession
    from soundvision.sim import scenarios
    cfg = load_config(None)
    cfg.record.max_mb = 0.02
    sess = SimSession(scenarios()["clear_after_person"], cfg)
    live = _FakeLive(sess)
    rec = Recorder(cfg, tmp_path / "rec")
    rec.on_start(live)
    while not sess.done:
        frame, res = sess.step()
        rec.on_step(live, frame, res, sess.world.t)
    assert not rec.active and "MB" in rec.stopped_because
    assert rec.size_mb() < 0.2                                 # it stopped soon after the limit
    heard = [x for _, _, x in sess.audio.events]
    assert "recording on" in heard and "recording stopped" in heard
    rows = len(list(csv.reader(open(tmp_path / "rec" / "steps.csv"))))
    assert 1 < rows < sess.step_no


def test_recording_does_not_start_on_a_full_sd_card(tmp_path):
    from soundvision.simsession import SimSession
    from soundvision.sim import scenarios
    cfg = load_config(None)
    sess = SimSession(scenarios()["glass_door"], cfg)
    rec = Recorder(cfg, tmp_path / "rec", disk_free=lambda p: 200.0)
    rec.on_start(_FakeLive(sess))
    assert not rec.active and not (tmp_path / "rec").exists()
    assert any(x == "recording not started" for _, _, x in sess.audio.events)


def test_recording_is_off_unless_asked_for():
    from soundvision.app import parse_args
    assert parse_args([]).record is False
    assert parse_args(["--record"]).record is True


def test_record_on_a_laptop_video_with_fake_sensors(tmp_path):
    from soundvision.app import run_live
    from soundvision.audio import RecordingAudio
    from soundvision.config import laptop_overrides
    from soundvision.detector import NullDetector
    from soundvision.fakes import write_sim_video
    video = write_sim_video(tmp_path / "v.avi", "approach_person", seconds=2.0)
    cfg = load_config(None, laptop_overrides(video))
    cfg.system.systemd_watchdog = False
    cfg.system.show_hud = False
    cfg.system.log_dir = str(tmp_path / "logs")
    rec = Recorder(cfg, tmp_path / "rec")
    run_live(cfg, hooks=[rec], max_seconds=3.0, fake_sensors=True, detector=NullDetector(),
             audio=RecordingAudio())
    for name in ("steps", "ultrasonic", "radar"):
        rows = list(csv.reader(open(tmp_path / "rec" / f"{name}.csv")))
        assert len(rows) > 3, name
    rp = Replay(tmp_path / "rec", load_config(None)).run()     # and it replays
    assert len(rp.results) == len(rp.steps) > 3


def test_replay_to_test_cuts_the_walk_and_leaves_the_video_out(tmp_path):
    sys.path.insert(0, str(ROOT / "tools"))
    import replay_to_test
    record_sim("approach_person", tmp_path / "rec")
    # the cut holds the real "stop" (at 6.6 s on the full walk)
    assert replay_to_test.main([str(tmp_path / "rec"), "walk", "--from", "4", "--to", "8",
                                "--say", "stop", "--into", str(tmp_path / "tests")]) == 0
    dst = tmp_path / "tests" / "walk"
    assert not (dst / "video.avi").exists()
    times = [float(r["time_s"]) for r in csv.DictReader(open(dst / "steps.csv"))]
    assert 4.0 <= times[0] and times[-1] <= 8.0
    from soundvision.app import main
    assert main(["--replay", str(dst), "--config", "none", "--quiet-log"]) == 0
    (dst / "expect.yaml").write_text("say: [traffic light]\n")
    assert main(["--replay", str(dst), "--config", "none", "--quiet-log"]) == 1


def test_copy_recording_keeps_the_video_when_asked(tmp_path):
    record_sim("approach_person", tmp_path / "rec")
    dst = copy_recording(tmp_path / "rec", tmp_path / "cut", 1.0, 2.0, keep_video=True)
    import cv2
    cap = cv2.VideoCapture(str(dst / "video.avi"))
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()
    frames = [int(r["video_frame"]) for r in csv.DictReader(open(dst / "steps.csv"))]
    kept = sorted(f for f in frames if f >= 0)
    assert kept == list(range(n)) and 4 <= n <= 7
