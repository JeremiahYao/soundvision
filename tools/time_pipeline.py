#!/usr/bin/env python3
"""How long each step of the pipeline takes, frame by frame.

Run it on the Pi with the AI HAT+ to see where the time goes and whether a
C++ rewrite could make SoundVision faster:

    python tools/time_pipeline.py                         3 minutes on the camera
    python tools/time_pipeline.py --depth hailo           ... with the depth model
    python tools/time_pipeline.py --video walk.mp4        the same footage every run
    python tools/time_pipeline.py --video walk.mp4 --video-fps 19.4   ... at the Pi's camera pace
    python tools/time_pipeline.py --compare A.csv B.csv   two runs side by side
    python tools/time_pipeline.py --laptop --seconds 20   no Pi (webcam, fake sensors)
    python tools/time_pipeline.py --save-boxes            also write boxes.csv (for tools/box_noise.py)

Stop the SoundVision service first (sudo systemctl stop soundvision): only
one program can use the camera and the AI chip.

Each run writes a folder under --out (default logs/timing/) with frames.csv
(one row per frame, all times in milliseconds), summary.md and
config_used.json. The first 30 frames are left out (warm-up).

With --save-boxes it also writes boxes.csv: one row for every detection, with
the track it was matched to (t_s, frame, track_id, class_id, label, score,
x1, y1, x2, y2; times in seconds from the first frame, boxes in pixels), and
one row with only t_s and frame for a frame with no detection, so that a
missed frame shows. Every frame is in it, the warm-up ones too.
tools/box_noise.py reads it and says how messy the camera's boxes are.

With --video every frame of the file is processed in order, as fast as the
pipeline can (the file is played again from the start until --seconds is
up): the same frames every run, so two runs can be compared fairly. There is
no camera to wait for then; "waiting for camera" is the time to decode the
video.

The stages are marked in the code with soundvision/timing.py (off unless this
tool switches it on). README, "Measuring speed on the Pi", explains the table.
"""
from __future__ import annotations

import argparse
import csv
import dataclasses
import json
import math
import platform
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from soundvision.timing import CHIP_STAGES, COLUMNS, STEP_STAGES  # noqa: E402

WARMUP_FRAMES = 30
TARGET_FPS = 10.0               # design target: at least 10 frames a second
TARGET_PHOTO_TO_SOUND_MS = 500  # design target: sound within 0.5 s of the photo

LABELS = {
    "frame_age": "Frame age (camera to step start)",
    "wait_camera": "Waiting for camera",
    "pose": "Pose (IMU) and ground model",
    "detector_prep": "Detector: prep (Python)",
    "detector_chip": "Detector: AI chip",
    "detector_post": "Detector: after-processing (Python)",
    "zoom_prep": "Light zoom: prep (Python)",
    "zoom_chip": "Light zoom: AI chip",
    "zoom_post": "Light zoom: after-processing (Python)",
    "tracker": "Tracker",
    "depth_prep": "Depth: prep (Python)",
    "depth_chip": "Depth: AI chip",
    "depth_post": "Depth: after-processing (Python)",
    "sensors": "Ultrasonic and radar reads",
    "scene": "Scene build (distances, corridor, TTC)",
    "lights": "Traffic light module",
    "patterns": "Ground patterns (steps, zebra)",
    "monitors": "Monitors",
    "alerts": "Alert engine",
    "audio": "Audio hand-off",
    "other": "Rest of step (unmarked Python)",
    "outside": "Main loop outside step (Python)",
    "step": "Total step time",
    "loop": "Frame time (loop to loop)",
    "photo_to_sound": "Photo to sound (frame age + step)",
}


# ---------------------------------------------------------------------------
# statistics


def _finite(xs) -> List[float]:
    return [float(x) for x in xs if x is not None and not (isinstance(x, float) and math.isnan(x))]


def percentile(xs: Sequence[float], q: float) -> float:
    """Linear-interpolation percentile (as numpy's default), q in 0..100."""
    v = sorted(_finite(xs))
    if not v:
        return float("nan")
    k = (len(v) - 1) * q / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def describe(xs: Sequence[float]) -> Dict[str, float]:
    v = _finite(xs)
    if not v:
        return {"mean": float("nan"), "median": float("nan"), "p95": float("nan"), "max": float("nan"), "n": 0}
    return {"mean": sum(v) / len(v), "median": percentile(v, 50), "p95": percentile(v, 95),
            "max": max(v), "n": len(v)}


def analyse(rows: List[Dict[str, float]], camera_fps: Optional[float] = 30.0) -> Dict[str, object]:
    """All the numbers of the summary, from the per-frame rows. camera_fps:
    the camera's own rate, which no rewrite can beat (None for a video run:
    no camera)."""
    col = {c: [r.get(c, float("nan")) for r in rows] for c in COLUMNS}
    stats: Dict[str, Dict[str, float]] = {}
    for s in ["frame_age", "wait_camera", "step", "loop"] + STEP_STAGES + ["other"]:
        stats[s] = describe(col[s + "_ms"])
    stats["photo_to_sound"] = describe([a + b for a, b in zip(col["frame_age_ms"], col["step_ms"])
                                        if not math.isnan(a) and not math.isnan(b)])
    loop = stats["loop"]["mean"]
    wait = stats["wait_camera"]["mean"] if stats["wait_camera"]["n"] else 0.0
    step = stats["step"]["mean"]
    outside = max(0.0, loop - wait - step) if not math.isnan(loop) else 0.0
    stats["outside"] = {"mean": outside, "median": float("nan"), "p95": float("nan"),
                        "max": float("nan"), "n": len(rows)}
    chip = sum(stats[s]["mean"] for s in CHIP_STAGES)
    python = step - chip + outside
    fps = 1000.0 / loop if loop and not math.isnan(loop) else float("nan")
    worst = percentile(col["loop_ms"], 99)
    fps_worst = 1000.0 / worst if worst and not math.isnan(worst) else float("nan")
    # Even if all Python took no time at all, a frame would still need the AI
    # chip, and the camera can't deliver frames faster than its own rate.
    best_frame = loop - python - wait
    capped = False
    if camera_fps and not math.isnan(loop) and best_frame < 1000.0 / camera_fps:
        best_frame, capped = 1000.0 / camera_fps, True
    return {"stats": stats, "frames": len(rows), "loop_ms": loop, "chip_ms": chip,
            "python_ms": python, "wait_ms": wait, "outside_ms": outside,
            "python_pct": 100.0 * python / loop if loop else float("nan"),
            "chip_pct": 100.0 * chip / loop if loop else float("nan"),
            "wait_pct": 100.0 * wait / loop if loop else float("nan"),
            "fps": fps, "fps_worst_1pct": fps_worst,
            "fps_no_python": (1000.0 / best_frame if best_frame > 1e-3 else float("inf"))
            if not math.isnan(best_frame) else float("nan"),
            "capped_by_camera": capped, "camera_fps": camera_fps}


def verdict_line(a: Dict[str, object]) -> str:
    b = a["fps_no_python"]
    to = f"to {b:.1f} fps" if b < 1000 else "to over 1000 fps: nothing ran on the AI chip in this run"
    line = (f"Python code takes {a['python_pct']:.0f}% of each frame. Even an infinitely fast "
            f"C++ rewrite could save at most {a['python_ms']:.1f} ms per frame "
            f"(from {a['fps']:.1f} fps {to}).")
    if a["capped_by_camera"]:
        line += f" The camera's own {a['camera_fps']:g} fps is then the limit."
    return line


def sim_command(fps: float) -> str:
    return f"python -m soundvision --sim all --fps {fps:.1f}"


def _ms(x: float) -> str:
    return "-" if x is None or math.isnan(x) else f"{x:.1f}"


def summary_markdown(rows: List[Dict[str, float]], info: Dict[str, object],
                     camera_fps: Optional[float] = 30.0, video_note: Optional[float] = None,
                     background: Optional[str] = None, alerts: Optional[List[str]] = None) -> str:
    """video_note: for a video run, the device camera's fps (said in a note).
    background: a line about work done beside the main loop. alerts: the
    Alerts section (alert_lines)."""
    a = analyse(rows, camera_fps)
    st = a["stats"]
    loop = a["loop_ms"]
    out = ["# Pipeline timing", ""]
    out.append(f"**{verdict_line(a)}**")
    out.append("")
    flags = []
    if not math.isnan(a["fps"]) and a["fps"] < TARGET_FPS:
        flags.append(f"WARNING: {a['fps']:.1f} fps is below the {TARGET_FPS:g} fps design target.")
    p2s = st["photo_to_sound"]
    if p2s["n"] and p2s["p95"] > TARGET_PHOTO_TO_SOUND_MS:
        flags.append(f"WARNING: photo to sound is {p2s['p95']:.0f} ms in 95% of frames "
                     f"(worst {p2s['max']:.0f} ms), over the {TARGET_PHOTO_TO_SOUND_MS} ms design target.")
    if not flags:
        flags.append(f"Design targets met: at least {TARGET_FPS:g} fps, and photo to sound "
                     f"under {TARGET_PHOTO_TO_SOUND_MS} ms in 95% of frames.")
    out += [f"* {f}" for f in flags]
    if video_note:
        out.append(f"* Video run: frames came from a file as fast as the pipeline took them, so the "
                   f"frame rate is the pipeline's own speed. On the device the camera gives at most "
                   f"{video_note:g} fps, and frame age is about one camera frame more.")
    out.append("")
    out.append(f"* Frames measured: {a['frames']} (the first {WARMUP_FRAMES} were left out as warm-up)")
    out.append(f"* Frame rate: {_ms(a['fps'])} fps on average, {_ms(a['fps_worst_1pct'])} fps "
               "in the slowest 1% of frames")
    if p2s["n"]:
        out.append(f"* Photo to sound: {_ms(p2s['mean'])} ms on average, {_ms(p2s['p95'])} ms in 95% "
                   f"of frames, {_ms(p2s['max'])} ms at worst. This is from the camera handing the "
                   "frame to SoundVision to the sound being handed to the sound card; the camera's "
                   "own exposure and buffering before that, and the sound card and headphone delay "
                   "after it, are **not** included.")
    out.append("")
    out.append("## Where a frame's time goes")
    out.append("")
    out.append("| Group | ms per frame | % of frame time |")
    out.append("|---|---:|---:|")
    out.append(f"| AI chip (Hailo inference, incl. the PCIe copy) | {_ms(a['chip_ms'])} | {_ms(a['chip_pct'])} |")
    out.append(f"| Python (everything else in the main loop) | {_ms(a['python_ms'])} | {_ms(a['python_pct'])} |")
    out.append(f"| Waiting for camera | {_ms(a['wait_ms'])} | {_ms(a['wait_pct'])} |")
    out.append(f"| **Frame time** | **{_ms(loop)}** | 100 |")
    out.append("")
    out.append("## Each stage (ms)")
    out.append("")
    out.append("| Stage | mean | median | 95% | max | % of frame time |")
    out.append("|---|---:|---:|---:|---:|---:|")
    order = (["frame_age", "wait_camera"] + STEP_STAGES + ["other", "step", "outside", "loop", "photo_to_sound"])
    for s in order:
        d = st[s]
        if s in STEP_STAGES and not (d["max"] > 0):
            continue                    # stage not used in this run
        pct = "" if s in ("frame_age", "photo_to_sound", "loop") else _ms(100.0 * d["mean"] / loop if loop else float("nan"))
        name = LABELS[s] + (" *" if s in CHIP_STAGES else "")
        out.append(f"| {name} | {_ms(d['mean'])} | {_ms(d['median'])} | {_ms(d['p95'])} | {_ms(d['max'])} | {pct} |")
    out.append("")
    if background:
        out.append(background)
        out.append("")
    out.append("\\* runs on the AI chip. \"Python\" includes OpenCV and numpy calls made from Python: "
               "they are already C code inside, so a C++ rewrite would gain less there than the table "
               "suggests. The verdict is an upper bound.")
    out.append("")
    if alerts:
        out += alerts
    out.append("## Run the simulator at this speed")
    out.append("")
    out.append("```")
    out.append(sim_command(a["fps"]))
    out.append("```")
    out.append("")
    out.append("## Run details (to repeat it)")
    out.append("")
    for k, v in info.items():
        out.append(f"* {k}: {v}")
    out.append("")
    return "\n".join(out)


# ---------------------------------------------------------------------------
# CSV


def read_csv(path) -> List[Dict[str, float]]:
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            rows.append({k: (float(v) if v not in ("", None) else float("nan")) for k, v in r.items()})
    return rows


class CsvRows:
    """Timer callback: keeps the rows after warm-up and writes them to the CSV."""

    def __init__(self, path: Path, warmup: int = WARMUP_FRAMES):
        self.path = path
        self.warmup = warmup
        self.rows: List[Dict[str, float]] = []
        self.seen = 0
        self._f = open(path, "w", newline="")
        self._w = csv.writer(self._f)
        self._w.writerow(COLUMNS)

    def __call__(self, row: Dict[str, float]) -> None:
        self.seen += 1
        if self.seen <= self.warmup:
            return
        row = dict(row, frame=self.seen - 1)
        self.rows.append(row)
        self._w.writerow([("" if isinstance(row[c], float) and math.isnan(row[c]) else
                           (f"{row[c]:.3f}" if isinstance(row[c], float) else row[c])) for c in COLUMNS])
        if len(self.rows) % 50 == 0:
            self._f.flush()

    def close(self) -> None:
        self._f.close()


def compare(path_a: str, path_b: str, camera_fps: Optional[float] = None) -> str:
    """Two runs side by side (mean ms per stage)."""
    a, b = analyse(read_csv(path_a), camera_fps), analyse(read_csv(path_b), camera_fps)
    out = ["# Timing comparison", "", f"* A: {path_a} ({a['frames']} frames)",
           f"* B: {path_b} ({b['frames']} frames)", "",
           "| Stage (mean ms) | A | B | B - A | change |", "|---|---:|---:|---:|---:|"]

    def row(name, x, y):
        d = y - x
        pct = f"{100.0 * d / x:+.0f}%" if x and not math.isnan(x) and abs(x) > 1e-9 else ""
        out.append(f"| {name} | {_ms(x)} | {_ms(y)} | {'-' if math.isnan(d) else f'{d:+.1f}'} | {pct} |")

    for s in ["frame_age", "wait_camera"] + STEP_STAGES + ["other", "step", "loop", "photo_to_sound"]:
        x, y = a["stats"][s]["mean"], b["stats"][s]["mean"]
        if s in STEP_STAGES and not (a["stats"][s]["max"] > 0 or b["stats"][s]["max"] > 0):
            continue
        row(LABELS[s], x, y)
    row("AI chip total", a["chip_ms"], b["chip_ms"])
    row("Python total", a["python_ms"], b["python_ms"])
    row("Frames per second (average)", a["fps"], b["fps"])
    row("Frames per second (slowest 1%)", a["fps_worst_1pct"], b["fps_worst_1pct"])
    out += ["", f"A: {verdict_line(a)}", "", f"B: {verdict_line(b)}", ""]
    return "\n".join(out)


# ---------------------------------------------------------------------------
# run details


def _read(path: str) -> Optional[str]:
    try:
        return Path(path).read_text().replace("\x00", "").strip()
    except OSError:
        return None


def run_details() -> Dict[str, object]:
    from soundvision.monitors import read_temperature, read_throttled
    temp = read_temperature()
    thr = read_throttled()
    try:
        commit = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"],
                                capture_output=True, text=True, timeout=5).stdout.strip()
        dirty = subprocess.run(["git", "-C", str(ROOT), "status", "--porcelain", "--untracked-files=no"],
                               capture_output=True, text=True, timeout=5).stdout.strip()
        commit = (commit or "unknown") + (" (with uncommitted changes)" if dirty else "")
    except Exception:
        commit = "unknown"
    return {
        "computer": _read("/proc/device-tree/model") or f"not a Raspberry Pi ({platform.machine()}, {platform.processor() or platform.system()})",
        "cpu_temp_start_c": f"{temp:.1f}" if temp is not None else "n/a",
        "throttled_start": _throttle_words(thr),
        "git_commit": commit,
        "python": platform.python_version(),
    }


def _throttle_words(value: Optional[int]) -> str:
    if value is None:
        return "n/a (no vcgencmd: not a Pi)"
    from soundvision.soak import THROTTLED_EVER, THROTTLED_NOW, UNDERVOLT_EVER, UNDERVOLT_NOW
    words = [w for bit, w in ((UNDERVOLT_NOW, "under-voltage now"), (THROTTLED_NOW, "throttled now"),
                              (UNDERVOLT_EVER, "under-voltage since boot"),
                              (THROTTLED_EVER, "throttled since boot")) if value & bit]
    return f"0x{value:x}" + (f" ({', '.join(words)})" if words else " (fine)")


# ---------------------------------------------------------------------------
# frame source for --video


class EveryFrameVideo:
    """Hands out every frame of a video file in order, as soon as it is asked
    (no frames dropped, no waiting for the file's own frame rate), and plays
    the file again from the start at the end. With fps, at most that many
    frames a second, like a camera: a frame asked for early waits its turn."""

    finished = False
    error = None

    def __init__(self, path: str, size=None, loop: bool = True, fps: Optional[float] = None):
        self.path = path
        self.size = size
        self.loop = loop
        self.fps = fps
        self.cap = None
        self._next = None

    def start(self) -> "EveryFrameVideo":
        import cv2
        self.cap = cv2.VideoCapture(self.path)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open video {self.path!r}")
        return self

    def latest(self, timeout: float = 1.0):
        import cv2
        ok, frame = self.cap.read()
        if not ok and self.loop:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.cap.read()
        if not ok:
            self.finished = True
            return None, 0.0
        if self.size and (frame.shape[1], frame.shape[0]) != tuple(self.size):
            frame = cv2.resize(frame, tuple(self.size))
        if self.fps:
            now = time.monotonic()
            if self._next is not None and now < self._next:
                time.sleep(self._next - now)
            self._next = max(now, self._next or now) + 1.0 / self.fps
        return frame, time.monotonic()

    def stop(self) -> None:
        if self.cap is not None:
            self.cap.release()


class StopAfter:
    """run_live hook: ends the run --seconds after the warm-up frames."""

    def __init__(self, seconds: float, sink: CsvRows, no_frames_s: float = 60.0):
        self.seconds = seconds
        self.sink = sink
        self.no_frames_s = no_frames_s
        self.t0: Optional[float] = None
        self.t_last: Optional[float] = None      # the last frame after warm-up
        self.first: Optional[float] = None
        self.done = False
        self.no_frames = False
        self.detector = self.depth_model = "?"
        self.problems: List[str] = []
        self.background_ms: List[float] = []
        self.alerts: List[tuple] = []           # (seconds, priority, key, text) after warm-up

    def on_start(self, live) -> None:
        self.detector = type(live.detector).__name__ if live.detector is not None else "none"
        self.depth_model = "on" if live.depth is not None else "off"
        self.problems = list(live.problems)

    def on_step(self, live, frame, res, now) -> None:
        if self.first is None:
            self.first = time.monotonic()
        if not self.sink.seen and time.monotonic() - self.first > self.no_frames_s:
            self.done = self.no_frames = True     # the camera gives no frames
            return
        if self.t0 is None and self.sink.rows:
            self.t0 = time.monotonic()
        if self.t0 is not None:
            self.t_last = time.monotonic()
        if self.t0 is not None and res is not None:
            t = time.monotonic() - self.t0
            self.alerts += [(t, a.priority.name, a.key, a.text) for a in res.alerts]
        if self.t0 is not None and time.monotonic() - self.t0 >= self.seconds:
            self.done = True

    def measured_s(self) -> float:
        """Seconds actually measured after warm-up: less than --seconds when
        the run ended early (a crash, Ctrl+C)."""
        if self.t0 is None or self.t_last is None:
            return 0.0
        return min(self.seconds, self.t_last - self.t0)

    def on_stop(self, live) -> None:
        # the steps/zebra check runs beside the main loop: its own times
        patterns = getattr(getattr(live, "pipe", None), "patterns", None)
        self.background_ms = list(getattr(patterns, "check_ms", []))


BOX_COLUMNS = ["t_s", "frame", "track_id", "class_id", "label", "score", "x1", "y1", "x2", "y2"]


class BoxRecorder:
    """run_live hook for --save-boxes: every detection of every frame and the
    track it was matched to, to boxes.csv."""

    def __init__(self, path: Path):
        self.path = Path(path)
        self._f = open(self.path, "w", newline="")
        self._w = csv.writer(self._f)
        self._w.writerow(BOX_COLUMNS)
        self.t0: Optional[float] = None
        self.rows = 0

    def on_start(self, live) -> None:
        pass

    def on_step(self, live, frame, res, now) -> None:
        if res is None or frame is None:
            return
        if self.t0 is None:
            self.t0 = now
        t = f"{now - self.t0:.4f}"
        n = getattr(getattr(live, "pipe", None), "frame_no", "")
        owner = {id(tr.det): tr.id for tr in res.tracks}
        if not res.detections:
            self._w.writerow([t, n] + [""] * (len(BOX_COLUMNS) - 2))
        for d in res.detections:
            x1, y1, x2, y2 = d.box
            self._w.writerow([t, n, owner.get(id(d), ""), d.class_id, d.label, f"{d.score:.3f}",
                              f"{x1:.1f}", f"{y1:.1f}", f"{x2:.1f}", f"{y2:.1f}"])
            self.rows += 1

    def on_stop(self, live) -> None:
        self.close()

    def close(self) -> None:
        if not self._f.closed:
            self._f.close()


def measured_words(measured: float, asked: float, whole: float) -> str:
    """The measured time for the summary; says so when the run ended early,
    so the per-minute alert rates (worked out from the measured time) are
    read right."""
    if measured < asked - 1.0:
        return (f"{measured:.0f} of the {asked:g} asked: THE RUN ENDED EARLY (crash or Ctrl+C); "
                f"whole run {whole:.0f} s, incl. start-up and warm-up")
    return f"{asked:g} (whole run {whole:.0f} s, incl. start-up and warm-up)"


REPEAT_WINDOW_S = 10.0


def alert_type(key: str) -> str:
    kind, _, rest = key.partition(":")
    if kind == "urgent":
        return "stop"
    if kind == "warn":
        return "obstacle warning"
    if kind == "sys":
        return f"system: {rest}"
    if kind == "info":
        return rest.replace("_", " ")
    return {"rear": "approaching from behind", "clear": "path clear"}.get(kind, kind)


def alert_track(key: str) -> Optional[str]:
    """The tracked object an obstacle alert is about ("camera:12"), if any."""
    kind, _, rest = key.partition(":")
    if kind in ("urgent", "warn") and rest.rpartition(":")[2].isdigit():
        return rest
    return None


def alert_stats(alerts: Sequence[tuple], seconds: float) -> Dict[str, object]:
    """alerts: (time s, priority name, key, text). Counts per type and priority,
    per minute, and how many were about a tracked object already announced in
    the REPEAT_WINDOW_S before (repeats)."""
    minutes = max(seconds, 1e-9) / 60.0
    rows: Dict[tuple, List[int]] = {}
    last_said: Dict[str, float] = {}
    repeats = 0
    tracked = 0
    for t, prio, key, _ in sorted(alerts):
        r = rows.setdefault((alert_type(key), prio), [0, 0])
        r[0] += 1
        track = alert_track(key)
        if track is not None:
            tracked += 1
            if t - last_said.get(track, -1e9) <= REPEAT_WINDOW_S:
                repeats += 1
                r[1] += 1
            last_said[track] = t
    by_priority: Dict[str, int] = {}
    for (_, prio), (n, _) in rows.items():
        by_priority[prio] = by_priority.get(prio, 0) + n
    return {"total": len(alerts), "minutes": minutes, "per_minute": len(alerts) / minutes,
            "rows": rows, "by_priority": by_priority, "repeats": repeats, "tracked": tracked}


PRIORITY_ORDER = ["URGENT", "WARNING", "SYSTEM", "INFO"]


def alert_lines(alerts: Sequence[tuple], seconds: float) -> List[str]:
    s = alert_stats(alerts, seconds)
    out = ["## Alerts", ""]
    out.append(f"* {s['total']} spoken alerts in {s['minutes']:.1f} min: {s['per_minute']:.1f} per minute "
               "(warning beeps and start-up messages are not counted)")
    if s["total"]:
        out.append("* By priority: " + ", ".join(
            f"{p} {s['by_priority'][p]} ({s['by_priority'][p] / s['minutes']:.1f}/min)"
            for p in PRIORITY_ORDER if p in s["by_priority"]))
        out.append(f"* Repeats: {s['repeats']} of the {s['tracked']} alerts about a tracked object came "
                   f"within {REPEAT_WINDOW_S:g} s of an earlier one about the same object (the same "
                   "track; a person lost and found again gets a new track and is not counted)")
        out.append("")
        out.append(f"| Type | Priority | count | per minute | repeats within {REPEAT_WINDOW_S:g} s |")
        out.append("|---|---|---:|---:|---:|")
        order = sorted(s["rows"].items(), key=lambda kv: (PRIORITY_ORDER.index(kv[0][1])
                                                          if kv[0][1] in PRIORITY_ORDER else 9, -kv[1][0]))
        for (kind, prio), (n, rep) in order:
            out.append(f"| {kind} | {prio} | {n} | {n / s['minutes']:.1f} | {rep} |")
    out.append("")
    return out


def background_line(check_ms: Sequence[float]) -> Optional[str]:
    if not check_ms:
        return None
    a = sorted(check_ms)
    p95 = a[min(len(a) - 1, int(round(0.95 * (len(a) - 1))))]
    return (f"Steps and zebra check, beside the main loop: {len(a)} checks, "
            f"{sum(a) / len(a):.1f} ms on average, {p95:.1f} ms in 95%, {a[-1]:.1f} ms at worst. "
            "It is not part of the step time above (\"Ground patterns\" there is only the hand-over); "
            "it slows the main loop only where it competes for the CPU.")


# ---------------------------------------------------------------------------


def build_config(args):
    from soundvision.config import laptop_overrides, load_config, video_size
    overrides: Dict[str, object] = {}
    if args.laptop:
        overrides = laptop_overrides(None)
    if args.video:
        size = video_size(args.video)
        if size is None:
            raise SystemExit(f"cannot read video {args.video!r}")
        # The video is upright already. On the Pi its frames are resized to the
        # camera's picture size (360 x 640 upright), so the work per frame is
        # the same as with the camera; on a laptop they keep their own size.
        cam = dict(overrides.get("camera", {}), source=args.video, rotate_deg=0, hflip=False, vflip=False)
        if args.laptop:
            cam.update(width=size[0], height=size[1])
        overrides["camera"] = cam
    if args.depth:
        overrides.setdefault("depth", {})["mode"] = args.depth
    if args.light_zoom:
        overrides.setdefault("modules", {})["light_zoom"] = True
    system = overrides.setdefault("system", {})
    system["show_hud"] = bool(args.show)       # drawing the debug window would be timed too
    if args.laptop:
        system["systemd_watchdog"] = False
    config_path = None if args.config == "none" else args.config
    if config_path and not Path(config_path).exists() and (ROOT / config_path).exists():
        config_path = str(ROOT / config_path)
    return load_config(config_path, overrides), overrides


def run(args, audio=None, detector=None) -> Path:
    """One timing run; returns the folder with the results."""
    from soundvision import timing           # looked up now: the modules may have been reloaded
    from soundvision.app import run_live

    cfg, overrides = build_config(args)
    stamp = time.strftime("%Y-%m-%d_%H%M%S")
    folder = Path(args.out) / f"{stamp}_{cfg.depth.mode}{'_video' if args.video else ''}{'_laptop' if args.laptop else ''}"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "config_used.json").write_text(json.dumps(dataclasses.asdict(cfg), indent=2, default=str))
    info: Dict[str, object] = run_details()
    sink = CsvRows(folder / "frames.csv")
    stopper = StopAfter(args.seconds, sink)
    hooks = [stopper]
    boxes = BoxRecorder(folder / "boxes.csv") if args.save_boxes else None
    if boxes is not None:
        hooks.append(boxes)
    camera = (EveryFrameVideo(args.video, (cfg.camera.width, cfg.camera.height), fps=args.video_fps)
              if args.video else None)
    print(f"Timing the pipeline for {args.seconds:g} s after {WARMUP_FRAMES} warm-up frames "
          f"(depth {cfg.depth.mode}, {'video ' + args.video if args.video else 'camera'}"
          f"{', laptop' if args.laptop else ''}) ...", flush=True)
    t_start = time.monotonic()
    timing.TIMER.start(keep_rows=False, on_row=sink)
    try:
        code = run_live(cfg, hooks=hooks, max_seconds=args.seconds + 300.0,
                        fake_sensors=args.laptop, detector=detector, audio=audio, camera=camera)
    finally:
        timing.TIMER.stop()
        sink.close()
        if boxes is not None:
            boxes.close()
    duration = time.monotonic() - t_start
    if stopper.no_frames:
        print("No camera frames came in 60 s: is the camera connected, and the SoundVision "
              "service stopped (sudo systemctl stop soundvision)?")
    from soundvision.monitors import read_temperature, read_throttled
    temp = read_temperature()
    info["cpu_temp_end_c"] = f"{temp:.1f}" if temp is not None else "n/a"
    info["throttled_end"] = _throttle_words(read_throttled())
    info.update({
        "depth_mode": cfg.depth.mode,
        "detector": f"{stopper.detector} (settings: {cfg.detector.backend}, "
                    f"{cfg.detector.hef_path if cfg.detector.backend == 'hailo' else cfg.detector.ultralytics_model})",
        "depth_model": stopper.depth_model + (f" ({cfg.depth.hef_path})" if cfg.depth.mode == "hailo" else ""),
        "start_up_problems": "; ".join(stopper.problems) or "none",
        "frames_from": (f"video {args.video} (every frame, in order, looped"
                        f"{f', at most {args.video_fps:g} fps' if args.video_fps else ''})")
                       if args.video else f"camera {cfg.camera.source} at {cfg.camera.fps} fps",
        "frame_size": f"{cfg.camera.width} x {cfg.camera.height}",
        "light_zoom": cfg.modules.light_zoom,
        "config": f"{args.config} with overrides {json.dumps(overrides)}; everything in config_used.json",
        "measured_seconds": measured_words(stopper.measured_s(), args.seconds, duration),
        "command": "python tools/time_pipeline.py " + " ".join(sys.argv[1:]) if sys.argv[0].endswith("time_pipeline.py") else "(from a test)",
        "exit_code": code,
    })
    text = summary_markdown(sink.rows, info,
                            camera_fps=(args.video_fps if args.video else cfg.camera.fps),
                            video_note=cfg.camera.fps if args.video and not args.video_fps else None,
                            background=background_line(stopper.background_ms),
                            alerts=alert_lines(stopper.alerts, stopper.measured_s()))
    with open(folder / "alerts.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "priority", "type", "key", "text"])
        for t, prio, key, words in stopper.alerts:
            w.writerow([f"{t:.2f}", prio, alert_type(key), key, words])
    (folder / "summary.md").write_text(text)
    print(text)
    print(f"\nSaved {folder / 'frames.csv'}, {folder / 'alerts.csv'} and {folder / 'summary.md'}")
    if boxes is not None:
        print(f"Saved {folder / 'boxes.csv'} ({boxes.rows} boxes): python tools/box_noise.py "
              f"{folder / 'boxes.csv'}")
    return folder


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=180.0, help="how long to measure, after warm-up (default 180)")
    ap.add_argument("--video", help="process every frame of this video instead of the camera")
    ap.add_argument("--video-fps", type=float, help="with --video: at most this many frames a second, "
                    "like the camera (e.g. the fps measured on the Pi)")
    ap.add_argument("--depth", choices=["geometry", "hailo"], help="distance mode (default: from the config)")
    ap.add_argument("--laptop", action="store_true", help="no Pi: webcam (or --video), fake sensors")
    ap.add_argument("--light-zoom", action="store_true", help="also time the traffic-light zoom")
    ap.add_argument("--show", action="store_true", help="show the debug window (its drawing is timed too)")
    ap.add_argument("--out", default="logs/timing/", help="folder for the results (default logs/timing/)")
    ap.add_argument("--config", default="config.yaml", help="settings file ('none' for the defaults)")
    ap.add_argument("--compare", nargs=2, metavar=("A.csv", "B.csv"), help="show two runs side by side")
    ap.add_argument("--save-boxes", action="store_true",
                    help="also write boxes.csv: every detection and its track (for tools/box_noise.py)")
    ap.add_argument("--verbose", action="store_true", help="also show libcamera's INFO and WARN lines")
    return ap.parse_args(argv)


def main(argv=None, audio=None, detector=None) -> int:
    args = parse_args(argv)
    if args.compare:
        text = compare(*args.compare)
        print(text)
        Path(args.out).mkdir(parents=True, exist_ok=True)
        path = Path(args.out) / f"compare_{time.strftime('%Y-%m-%d_%H%M%S')}.md"
        path.write_text(text)
        print(f"Saved {path}")
        return 0
    import logging
    logging.basicConfig(level=logging.WARNING, format="%(levelname)s %(name)s: %(message)s")
    from soundvision.capture import set_libcamera_verbose
    set_libcamera_verbose(args.verbose)
    run(args, audio=audio, detector=detector)
    return 0


if __name__ == "__main__":
    sys.exit(main())
