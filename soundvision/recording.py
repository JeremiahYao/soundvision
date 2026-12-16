"""Record a walk on the Pi, replay it on a laptop.

    python -m soundvision --record                 # on the Pi, off by default
    python -m soundvision --replay recordings/2026-12-16_101500
    python tools/replay_to_test.py recordings/2026-12-16_101500 kerb_missed --say "stop"

A recording is a folder:

    video.avi       small, low frame rate video of what the camera saw (upright)
    steps.csv       one row per pipeline step: time, video frame number, the
                    tilt sensor's pitch and roll, and the detector's boxes
    ultrasonic.csv  every ultrasonic reading (time_s, metres)
    radar.csv       every radar report (same format as check_hardware.py radar --log)
    alerts.csv      every alert spoken (time_s, priority, key, text)
    meta.yaml       when, the camera size and the settings that were used

Times are seconds since SoundVision started. Recordings show people in public:
delete them once you have looked at them, and never share them.

The replay runs the real pipeline on the recorded detector boxes, tilt and
sensor readings with the settings you give it (so a fix can be checked against
the walk that went wrong). The recorded boxes are used rather than running a
detector again, because the video is too small for it; --detector runs one
anyway. The depth model (depth mode "hailo") is not replayed: the replay uses
the camera geometry.
"""
from __future__ import annotations

import csv
import logging
import shutil
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

from .config import Config, load_config
from .types import Alert, Detection, Pose, Priority

log = logging.getLogger(__name__)

STEP_FIELDS = ["time_s", "video_frame", "pitch_deg", "roll_deg", "from_imu", "detections"]


def _dets_to_text(dets) -> str:
    return ";".join(f"{d.class_id}:{d.score:.3f}:{d.box[0]:.1f}:{d.box[1]:.1f}:{d.box[2]:.1f}:{d.box[3]:.1f}"
                    for d in dets)


def _dets_from_text(text: str) -> List[Detection]:
    out = []
    for part in filter(None, (text or "").split(";")):
        c, s, x1, y1, x2, y2 = part.split(":")
        out.append(Detection((float(x1), float(y1), float(x2), float(y2)), float(s), int(c)))
    return out


def disk_free_mb(path) -> Optional[float]:
    try:
        return shutil.disk_usage(path).free / 1e6
    except OSError:
        return None


class Recorder:
    """A run_live hook (also used with the simulator). Writes the folder
    described above and stops, saying so, at the size limit."""

    def __init__(self, cfg: Config, folder: Optional[Path] = None, say: bool = True,
                 disk_free=disk_free_mb):
        self.cfg = cfg
        rc = cfg.record
        self.folder = Path(folder) if folder else Path(rc.dir) / time.strftime("%Y-%m-%d_%H%M%S")
        self.say = say
        self.disk_free = disk_free
        self.active = False
        self.stopped_because = ""
        self.frames = 0
        self._next_video = 0.0
        self._files: Dict[str, object] = {}
        self._writers: Dict[str, csv.writer] = {}
        self._video = None
        self._t0 = 0.0
        self._checked = 0.0
        self._radar_logger = None
        self._sensors = []
        self._video_bytes = 0
        self._frame_bytes = 0

    # -- hook ------------------------------------------------------------------------
    def on_start(self, live) -> None:
        import yaml

        from .radarlog import RadarLogger

        free = self.disk_free(self.folder.parent if self.folder.parent.exists() else ".")
        if free is not None and free < self.cfg.record.min_free_disk_mb:
            self._stop(live, f"only {free:.0f} MB free on the SD card", start=True)
            return
        self.folder.mkdir(parents=True, exist_ok=True)
        self._t0 = live.start
        for name, fields in (("steps", STEP_FIELDS), ("ultrasonic", ["time_s", "metres"]),
                             ("alerts", ["time_s", "priority", "key", "text"])):
            fh = open(self.folder / f"{name}.csv", "w", newline="", encoding="utf-8")
            w = csv.writer(fh)
            w.writerow(fields)
            self._files[name], self._writers[name] = fh, w
        if getattr(live, "ultra", None) is not None:
            live.ultra.listeners.append(self._on_ultrasonic)
            self._sensors.append((live.ultra, self._on_ultrasonic))
        if getattr(live, "radar", None) is not None:
            self._radar_logger = RadarLogger(self.folder / "radar.csv", t0=self._t0)
            live.radar.listeners.append(self._radar_logger)
            self._sensors.append((live.radar, self._radar_logger))
        cam = self.cfg.camera
        meta = {"started": time.strftime("%Y-%m-%d %H:%M:%S"), "camera_width": cam.width,
                "camera_height": cam.height, "video_fps": self.cfg.record.fps,
                "depth_mode": self.cfg.depth.mode, "config": self.cfg.to_dict()}
        with open(self.folder / "meta.yaml", "w", encoding="utf-8") as f:
            yaml.safe_dump(meta, f, sort_keys=False)
        self.active = True
        log.info("recording to %s", self.folder)
        if self.say:
            live.pipe.say(Alert(Priority.SYSTEM, "record", ["recording on"], created=live.start), live.start)

    def on_step(self, live, frame, res, now: float) -> None:
        if not self.active:
            return
        t = now - self._t0
        vf = -1
        if frame is not None and t >= self._next_video:
            vf = self._write_frame(frame)
            self._next_video = max(self._next_video + 1.0 / self.cfg.record.fps, t)
        pose = res.scene.pose if (res is not None and res.scene.pose is not None) else None
        pitch = roll = ""
        from_imu = ""
        if pose is not None:
            pitch, roll = f"{np.degrees(pose.pitch_rad):.3f}", f"{np.degrees(pose.roll_rad):.3f}"
            from_imu = int(pose.from_imu)
        dets = res.detections if (res is not None and frame is not None) else None
        self._writers["steps"].writerow([f"{t:.4f}", vf, pitch, roll, from_imu,
                                         "-" if dets is None else _dets_to_text(dets)])
        for a in (res.alerts if res is not None else []):
            self._writers["alerts"].writerow([f"{t:.4f}", a.priority.name, a.key, a.text])
        if now - self._checked >= 2.0:
            self._checked = now
            for fh in self._files.values():
                fh.flush()
            self._check_limits(live)

    def on_stop(self, live) -> None:
        self._close()

    # -- internals -----------------------------------------------------------------
    def _on_ultrasonic(self, t: float, metres: float) -> None:
        w = self._writers.get("ultrasonic")
        if w is not None and self.active:
            w.writerow([f"{t - self._t0:.4f}", f"{metres:.3f}"])

    def _write_frame(self, frame) -> int:
        import cv2
        h, w = frame.shape[:2]
        s = self.cfg.record.scale
        size = (max(16, int(w * s)) // 2 * 2, max(16, int(h * s)) // 2 * 2)
        if self._video is None:
            self._video = cv2.VideoWriter(str(self.folder / "video.avi"), cv2.VideoWriter_fourcc(*"MJPG"),
                                          self.cfg.record.fps, size)
        small = cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
        self._video.write(small)
        # OpenCV keeps the video in its buffer, so the file size lags: count
        # the bytes from a JPEG of the same picture (MJPG is JPEG frames)
        if self.frames % 10 == 0:
            ok, buf = cv2.imencode(".jpg", small)
            self._frame_bytes = len(buf) if ok else self._frame_bytes
        self._video_bytes += self._frame_bytes
        self.frames += 1
        return self.frames - 1

    def size_mb(self) -> float:
        files = sum(p.stat().st_size for p in self.folder.iterdir() if p.is_file() and p.name != "video.avi")
        video = self.folder / "video.avi"
        on_disk = video.stat().st_size if video.exists() else 0
        return (files + max(on_disk, self._video_bytes)) / 1e6

    def _check_limits(self, live) -> None:
        rc = self.cfg.record
        size = self.size_mb()
        if size >= rc.max_mb:
            self._stop(live, f"the recording reached {size:.0f} MB (record.max_mb)")
            return
        free = self.disk_free(self.folder)
        if free is not None and free < rc.min_free_disk_mb:
            self._stop(live, f"only {free:.0f} MB left on the SD card (record.min_free_disk_mb)")

    def _stop(self, live, why: str, start: bool = False) -> None:
        self.stopped_because = why
        log.warning("recording stopped: %s", why)
        self._close()
        if self.say:
            now = time.monotonic() if not hasattr(live, "now") else live.now()
            words = ["recording not started"] if start else ["recording stopped"]
            live.pipe.say(Alert(Priority.SYSTEM, "record", words, created=now), now)

    def _close(self) -> None:
        self.active = False
        for sensor, fn in self._sensors:
            if fn in sensor.listeners:
                sensor.listeners.remove(fn)
        self._sensors = []
        if self._radar_logger is not None:
            self._radar_logger.close()
            self._radar_logger = None
        for fh in self._files.values():
            fh.close()
        self._files, self._writers = {}, {}
        if self._video is not None:
            self._video.release()
            self._video = None


# -- the simulator, recorded (for tests and to try the replay without a Pi) --------

class _SimLive:
    def __init__(self, sess):
        self.pipe, self.ultra, self.radar, self.start = sess.pipe, sess.ultra, sess.radar, 0.0
        self._sess = sess

    def now(self) -> float:
        return self._sess.world.t


def record_sim(scenario: str, folder, cfg: Optional[Config] = None, seed: int = 1):
    """Run a simulator scenario with the recorder on. Returns the SimSession."""
    from .sim import scenarios
    from .simsession import SimSession
    cfg = cfg or load_config(None)
    sess = SimSession(scenarios()[scenario], cfg, seed=seed)
    live = _SimLive(sess)
    rec = Recorder(cfg, Path(folder), say=False)
    rec.on_start(live)
    while not sess.done:
        frame, res = sess.step()
        rec.on_step(live, frame, res, sess.world.t)
    rec.on_stop(live)
    return sess


# -- replay ---------------------------------------------------------------------------

def _read_csv(path: Path) -> List[dict]:
    if not path.exists():
        return []
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


class Replay:
    """The pipeline run again on a recording, on a virtual clock."""

    def __init__(self, folder, cfg: Optional[Config] = None, detector=None, audio=None,
                 start_s: float = 0.0, end_s: Optional[float] = None):
        import yaml

        from .audio import RecordingAudio
        from .geometry import CameraModel
        from .pipeline import Pipeline
        from .sensors.imu import PoseSource
        from .sensors.radar import Radar
        from .sensors.ultrasonic import Ultrasonic

        self.folder = Path(folder)
        meta = yaml.safe_load(open(self.folder / "meta.yaml", encoding="utf-8")) or {}
        self.meta = meta
        cfg = cfg or load_config(None)
        cfg.camera.width = int(meta.get("camera_width", cfg.camera.width))
        cfg.camera.height = int(meta.get("camera_height", cfg.camera.height))
        cfg.depth.mode = "geometry"
        cfg.system.log_alerts = False
        self.cfg = cfg
        self.steps = [r for r in _read_csv(self.folder / "steps.csv")
                      if float(r["time_s"]) >= start_s and (end_s is None or float(r["time_s"]) <= end_s)]
        self.ultra_rows = [(float(r["time_s"]), float(r["metres"]))
                           for r in _read_csv(self.folder / "ultrasonic.csv")]
        from .radarlog import read_log
        self.radar_rows = read_log(self.folder / "radar.csv") if (self.folder / "radar.csv").exists() else []
        self.recorded_alerts = [(float(r["time_s"]), r["priority"], r["text"])
                                for r in _read_csv(self.folder / "alerts.csv")]
        self._clock = {"t": 0.0}
        clock = lambda: self._clock["t"]  # noqa: E731
        self.audio = audio or RecordingAudio()
        self.ultra = Ultrasonic(cfg.ultrasonic, clock=clock) if (cfg.ultrasonic.enabled and self.ultra_rows) else None
        self.radar = Radar(cfg.radar, clock=clock) if (cfg.radar.enabled and self.radar_rows) else None
        self.camera = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg,
                                  cfg.camera.calibration_file)
        replay = self

        class RecordedPose(PoseSource):
            def get(self, now):
                return replay._pose

        self._pose = Pose(np.radians(cfg.mount.nominal_pitch_deg), 0.0, False)
        self.detector = detector
        self.pipe = Pipeline(cfg, self.camera, detector, self.audio, RecordedPose(cfg.mount), 0.0,
                             ultrasonic=self.ultra, radar=self.radar, read_hw=False)
        self._video = None
        self._video_next = 0
        self._frame = None
        self._ui = self._ri = 0
        self.results = []

    def _frame_for(self, vf: int):
        import cv2
        if vf >= 0 and (self.folder / "video.avi").exists():
            if self._video is None:
                self._video = cv2.VideoCapture(str(self.folder / "video.avi"))
                self._video_next = 0
            while self._video_next <= vf:
                ok, img = self._video.read()
                self._video_next += 1
                if not ok:
                    break
                if self._video_next - 1 == vf:
                    self._frame = cv2.resize(img, (self.cfg.camera.width, self.cfg.camera.height))
        if self._frame is None:
            self._frame = np.full((self.cfg.camera.height, self.cfg.camera.width, 3), 96, np.uint8)
        return self._frame

    def run(self, on_step=None) -> "Replay":
        for row in self.steps:
            t = float(row["time_s"])
            self._clock["t"] = t
            self.audio.set_time(t)
            while self._ui < len(self.ultra_rows) and self.ultra_rows[self._ui][0] <= t:
                ut, m = self.ultra_rows[self._ui]
                if self.ultra is not None:
                    self.ultra.push(m, t=ut)
                self._ui += 1
            while self._ri < len(self.radar_rows) and self.radar_rows[self._ri][0] <= t:
                rt, targets = self.radar_rows[self._ri]
                if self.radar is not None:
                    self.radar.push(targets, t=rt)
                self._ri += 1
            if row["pitch_deg"] != "":
                self._pose = Pose(np.radians(float(row["pitch_deg"])), np.radians(float(row["roll_deg"])),
                                  row["from_imu"] == "1")
            no_frame = row["detections"] == "-"
            frame = None if no_frame else self._frame_for(int(row["video_frame"]))
            dets = None if (no_frame or self.detector is not None) else _dets_from_text(row["detections"])
            res = self.pipe.step(frame, t, detections=dets)
            self.results.append(res)
            if on_step is not None:
                on_step(self, frame, res)
        if self._video is not None:
            self._video.release()
        return self

    def spoken(self) -> List[Tuple[float, str, str]]:
        return [e for e in self.audio.events if e[1] in ("URGENT", "WARNING", "INFO", "SYSTEM")]

    def check(self, expect: dict) -> Tuple[bool, List[str], List[str]]:
        """expect: {"say": [...], "not_say": [...]} (parts of spoken text)."""
        heard = " | ".join(e[2] for e in self.spoken()).lower()
        missing = [p for p in expect.get("say", []) if p.lower() not in heard]
        present = [p for p in expect.get("not_say", []) if p.lower() in heard]
        return not missing and not present, missing, present

    def close(self) -> None:
        self.pipe.close()


def load_expect(folder) -> Optional[dict]:
    import yaml
    p = Path(folder) / "expect.yaml"
    if not p.exists():
        return None
    return yaml.safe_load(open(p, encoding="utf-8")) or {}


def copy_recording(src, dst, start_s: float = 0.0, end_s: Optional[float] = None,
                   keep_video: bool = False) -> Path:
    """Copy (part of) a recording, e.g. into tests/replays/NAME. Without
    keep_video the video is left out - the replay only needs the boxes, and
    a test in the repository should not show people."""
    import cv2
    src, dst = Path(src), Path(dst)
    dst.mkdir(parents=True, exist_ok=True)
    shutil.copy(src / "meta.yaml", dst / "meta.yaml")

    def inside(t):
        return t >= start_s and (end_s is None or t <= end_s)

    steps = [r for r in _read_csv(src / "steps.csv") if inside(float(r["time_s"]))]
    frames = sorted({int(r["video_frame"]) for r in steps if int(r["video_frame"]) >= 0})
    renumber = {f: i for i, f in enumerate(frames)} if keep_video else {}
    with open(dst / "steps.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=STEP_FIELDS)
        w.writeheader()
        for r in steps:
            r["video_frame"] = renumber.get(int(r["video_frame"]), -1)
            w.writerow(r)
    # sensors from 3 s before the start, so the filters have history
    for name in ("ultrasonic", "radar", "alerts"):
        rows = _read_csv(src / f"{name}.csv")
        if not rows and not (src / f"{name}.csv").exists():
            continue
        lo = start_s - (0.0 if name == "alerts" else 3.0)
        keep = [r for r in rows if float(r["time_s"]) >= lo and (end_s is None or float(r["time_s"]) <= end_s)]
        with open(src / f"{name}.csv", newline="", encoding="utf-8") as f:
            fields = next(csv.reader(f))
        with open(dst / f"{name}.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(keep)
    if keep_video and frames and (src / "video.avi").exists():
        cap = cv2.VideoCapture(str(src / "video.avi"))
        out, i, want = None, 0, set(frames)
        while True:
            ok, img = cap.read()
            if not ok:
                break
            if i in want:
                if out is None:
                    fps = cap.get(cv2.CAP_PROP_FPS) or 5.0
                    out = cv2.VideoWriter(str(dst / "video.avi"), cv2.VideoWriter_fourcc(*"MJPG"), fps,
                                          (img.shape[1], img.shape[0]))
                out.write(img)
            i += 1
        cap.release()
        if out is not None:
            out.release()
    return dst
