"""Measuring how messy the camera's boxes are: time_pipeline --save-boxes
writes boxes.csv, tools/box_noise.py measures it (docs/messy_camera_progress.md)."""
import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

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
