"""Measuring how messy the camera's boxes are: time_pipeline --save-boxes
writes boxes.csv, tools/box_noise.py measures it (docs/messy_camera_progress.md)."""
import csv
import math
import random
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import box_noise as bn  # noqa: E402
import time_pipeline as tp  # noqa: E402


class TwoThings:
    """A fake detector: a person from frame 41 (after the warm-up), a chair
    every other frame from frame 50, nothing before."""

    def __init__(self):
        self.n = 0

    def detect(self, frame):
        from soundvision.types import Detection
        self.n += 1
        h, w = frame.shape[:2]
        out = []
        if self.n > 40:
            out.append(Detection((0.35 * w, 0.35 * h, 0.6 * w, 0.95 * h), 0.9, 0))
        if self.n > 50 and self.n % 2 == 0:
            out.append(Detection((0.05 * w, 0.6 * h, 0.2 * w, 0.9 * h), 0.6, 56))
        return out

    def close(self):
        pass


def test_save_boxes_writes_every_detection_and_its_track(tmp_path):
    from soundvision.audio import RecordingAudio
    from soundvision.fakes import write_sim_video
    video = write_sim_video(tmp_path / "v.avi", "approach_person", seconds=1.0)
    args = tp.parse_args(["--laptop", "--video", video, "--seconds", "2", "--out", str(tmp_path / "t"),
                          "--config", "none", "--save-boxes"])
    folder = tp.run(args, audio=RecordingAudio(), detector=TwoThings())
    with open(folder / "boxes.csv") as f:
        rows = list(csv.DictReader(f))
    assert list(rows[0].keys()) == tp.BOX_COLUMNS
    frames = [int(r["frame"]) for r in rows]
    assert frames == sorted(frames) and frames[0] == 1
    # every frame is there: an empty row when nothing was detected
    assert set(frames) == set(range(1, max(frames) + 1))
    empty = [r for r in rows if r["class_id"] == ""]
    assert empty and all(r["track_id"] == "" and r["x1"] == "" for r in empty)
    people = [r for r in rows if r["class_id"] == "0"]
    chairs = [r for r in rows if r["class_id"] == "56"]
    assert people and chairs
    assert people[0]["label"] == "person" and float(people[0]["score"]) == 0.9
    assert len({r["track_id"] for r in people}) == 1 and people[0]["track_id"] != ""
    assert {r["track_id"] for r in chairs}.isdisjoint({r["track_id"] for r in people})
    # boxes in pixels, times in seconds from the first frame, going up
    x1, y1, x2, y2 = (float(people[0][k]) for k in ("x1", "y1", "x2", "y2"))
    assert 0 < x1 < x2 and 0 < y1 < y2
    ts = [float(r["t_s"]) for r in rows]
    assert ts[0] == 0.0 and ts == sorted(ts)
    # a frame with two detections has two rows with the same time and frame
    both = [n for n in set(frames) if frames.count(n) == 2]
    assert both


def test_no_boxes_csv_without_the_flag(tmp_path):
    from soundvision.audio import RecordingAudio
    from soundvision.fakes import write_sim_video
    video = write_sim_video(tmp_path / "v.avi", "approach_person", seconds=1.0)
    args = tp.parse_args(["--laptop", "--video", video, "--seconds", "1", "--out", str(tmp_path / "t"),
                          "--config", "none"])
    folder = tp.run(args, audio=RecordingAudio(), detector=TwoThings())
    assert not (folder / "boxes.csv").exists()


# --- tools/box_noise.py on a made-up boxes.csv --------------------------------------------------

MESSY = dict(jitter=6.0, top_p=0.15, top_lo=0.3, top_hi=1.3, bottom_p=0.05, bottom_max=0.25,
             miss=0.10, merge=0.05)
CLEAN = dict(jitter=2.0, top_p=0.0, top_lo=1.0, top_hi=1.0, bottom_p=0.0, bottom_max=0.0,
             miss=0.0, merge=0.0)


def _made_up(path, n=3000, fps=15.0, seed=1, **k):
    """Two people for n frames, boxes made messy the way the simulator does it:
    person 1 walks up to the camera and back again (the box grows and
    shrinks), person 2 walks across in front of them now and then (so the two
    boxes are sometimes close and can merge). Person 1 gets a new track id
    halfway (an ID switch)."""
    rng = random.Random(seed)
    rows = []
    for f in range(1, n + 1):
        t = (f - 1) / fps
        phase = math.sin(2 * math.pi * t / 20.0)
        h1 = 180 + 120 * phase
        b1 = (300 - 0.2 * h1, 420 - h1, 300 + 0.2 * h1, 420)
        x2 = 300 + 260 * math.sin(2 * math.pi * t / 13.0)
        b2 = (x2 - 30, 260, x2 + 30, 420)
        truth = [("1" if f <= n // 2 else "3", b1), ("2", b2)]
        out = []
        for tid, (x1, y1, xb, y2) in truth:
            if rng.random() < 0.03 + k["miss"]:
                continue
            if k["top_p"] and rng.random() < k["top_p"]:
                y1 = y2 - (y2 - y1) * rng.uniform(k["top_lo"], k["top_hi"])
            if k["bottom_p"] and rng.random() < k["bottom_p"]:
                y2 = y2 + (y2 - y1) * rng.uniform(-k["bottom_max"], k["bottom_max"])
            j = k["jitter"]
            x1, y1, xb, y2 = (v + rng.uniform(-j, j) for v in (x1, y1, xb, y2))
            out.append([tid, x1, y1, xb, y2])
        if len(out) == 2 and k["merge"]:
            a, b = (bn.Box(0, 0, *[o[0], "0"] + o[1:]) for o in out)
            if bn._near(a, b) and rng.random() < k["merge"]:
                big = max(out, key=lambda o: (o[3] - o[1]) * (o[4] - o[2]))
                out = [[big[0], min(out[0][1], out[1][1]), min(out[0][2], out[1][2]),
                        max(out[0][3], out[1][3]), max(out[0][4], out[1][4])]]
        if not out:
            rows.append([f"{t:.4f}", f, "", "", "", "", "", "", "", ""])
        for tid, x1, y1, xb, y2 in out:
            rows.append([f"{t:.4f}", f, tid, 0, "person", "0.900", f"{x1:.1f}", f"{y1:.1f}",
                         f"{xb:.1f}", f"{y2:.1f}"])
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(tp.BOX_COLUMNS)
        w.writerows(rows)
    return path


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_box_noise_finds_the_messiness_it_was_given(tmp_path, seed):
    p = _made_up(tmp_path / "boxes.csv", seed=seed, **MESSY)
    m = bn.measure(*bn.read_boxes(p))
    s = bn.settings(m)
    print(bn.report(m))
    assert s["box_jitter_px"] == pytest.approx(6.0, abs=1.0)
    assert s["box_top_jump_p"] == pytest.approx(0.15, abs=0.04)
    assert s["box_top_jump_lo"] == pytest.approx(0.3, abs=0.1)
    assert s["box_top_jump_hi"] == pytest.approx(1.3, abs=0.15)     # wobble blurs it up a little
    assert s["box_bottom_jump_p"] == pytest.approx(0.05, abs=0.02)
    assert s["box_bottom_jump_max"] == pytest.approx(0.25, abs=0.06)
    assert s["box_extra_miss_p"] == pytest.approx(0.10, abs=0.02)
    assert s["box_merge_p"] == pytest.approx(0.05, abs=0.03)       # only ~400 close frames
    assert m.id_switches >= 1 and m.gaps.get(1, 0) > 50
    assert m.step_jumps                              # the literal "more than 25% in one frame"


def test_box_noise_on_a_clean_camera_finds_nothing_messy(tmp_path):
    p = _made_up(tmp_path / "boxes.csv", **CLEAN)
    m = bn.measure(*bn.read_boxes(p))
    s = bn.settings(m)
    assert s["box_jitter_px"] == pytest.approx(2.0, abs=0.5)
    assert s["box_top_jump_p"] == 0.0 and s["box_bottom_jump_p"] == 0.0
    assert s["box_extra_miss_p"] <= 0.01 and s["box_merge_p"] == 0.0
    assert not m.step_jumps


def test_box_noise_prints_plain_words_and_settings(tmp_path, capsys):
    p = _made_up(tmp_path / "boxes.csv", n=600, **MESSY)
    assert bn.main([str(p)]) == 0
    out = capsys.readouterr().out
    for words in ("Wobble", "Height jumps", "Flicker", "Merges", "ID switches", "box_jitter_px =",
                  "box_top_jump_p =", "box_extra_miss_p =", "box_merge_p ="):
        assert words in out


def test_box_noise_says_when_there_is_too_little(tmp_path):
    p = _made_up(tmp_path / "boxes.csv", n=40, **CLEAN)
    assert "record longer" in bn.report(bn.measure(*bn.read_boxes(p)))
