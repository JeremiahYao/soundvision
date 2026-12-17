"""Per-frame stage timer, for tools/time_pipeline.py.

OFF by default. The pipeline marks its stages like this:

    from .timing import TIMER as T
    with T.stage("tracker"):
        tracks = self.tracker.update(...)

When the timer is off, `T.stage()` hands back one shared do-nothing context
manager: nothing is measured, stored or changed (a few tenths of a
microsecond per stage). When it is on, each stage costs two
`time.perf_counter()` calls and a dictionary update, well under 0.5 ms per
frame in all.

Stages measured inside a group get the group's name in front:
`with T.group("zoom"): detector.detect(...)` turns the detector's "prep",
"chip" and "post" into "zoom_prep", "zoom_chip" and "zoom_post".

Stages must not be nested inside each other (a group is not a stage), so the
stage times of a frame never add up to more than its step time; what is left
over is "other".
"""
from __future__ import annotations

import contextlib
import time
from typing import Callable, Dict, List, Optional

# Stages inside Pipeline.step, in pipeline order (CSV column order).
STEP_STAGES = [
    "pose",
    "detector_prep", "detector_chip", "detector_post",
    "zoom_prep", "zoom_chip", "zoom_post",
    "tracker",
    "depth_prep", "depth_chip", "depth_post",
    "sensors",
    "scene",
    "lights",
    "patterns",
    "monitors",
    "alerts",
    "audio",
]
CHIP_STAGES = [s for s in STEP_STAGES if s.endswith("_chip")]
# Every column of a timing row, all in milliseconds except frame and t_s.
COLUMNS = (["frame", "t_s", "frame_age_ms", "wait_camera_ms", "loop_ms", "step_ms"]
           + [s + "_ms" for s in STEP_STAGES] + ["other_ms", "detections"])

_NULL = contextlib.nullcontext()


class _Stage:
    __slots__ = ("timer", "name", "t0")

    def __init__(self, timer: "StageTimer", name: str):
        self.timer = timer
        self.name = name
        self.t0 = 0.0

    def __enter__(self):
        self.t0 = time.perf_counter()
        return self

    def __exit__(self, *exc):
        dt = time.perf_counter() - self.t0
        cur = self.timer._cur
        cur[self.name] = cur.get(self.name, 0.0) + dt
        return False


class _Group:
    __slots__ = ("timer", "name", "prev")

    def __init__(self, timer: "StageTimer", name: str):
        self.timer = timer
        self.name = name
        self.prev = ""

    def __enter__(self):
        self.prev = self.timer._group
        self.timer._group = self.name
        return self

    def __exit__(self, *exc):
        self.timer._group = self.prev
        return False


class StageTimer:
    def __init__(self, clock: Callable[[], float] = time.perf_counter):
        self.on = False
        self.clock = clock
        self.rows: List[Dict[str, float]] = []
        self.on_row: Optional[Callable[[Dict[str, float]], None]] = None
        self._cur: Dict[str, float] = {}
        self._group = ""
        self._step_t0: Optional[float] = None
        self._prev_step_t0: Optional[float] = None
        self._pending: Dict[str, float] = {}
        self._frames = 0

    # -- switching on and off ------------------------------------------------------
    def start(self, keep_rows: bool = True, on_row=None) -> "StageTimer":
        """Switch on. Rows are kept in self.rows (keep_rows) and/or passed to on_row."""
        self.rows = []
        self.keep_rows = keep_rows
        self.on_row = on_row
        self._cur = {}
        self._group = ""
        self._step_t0 = self._prev_step_t0 = None
        self._pending = {}
        self._frames = 0
        self.on = True
        return self

    def stop(self) -> None:
        self.on = False
        self._cur = {}
        self._group = ""

    # -- marking stages --------------------------------------------------------------
    def stage(self, name: str):
        """Context manager timing one stage of the current frame."""
        if not self.on:
            return _NULL
        return _Stage(self, name)

    def sub(self, part: str):
        """A part ("prep", "chip", "post") of the current group's work."""
        if not self.on:
            return _NULL
        return _Stage(self, f"{self._group or 'detector'}_{part}")

    def group(self, name: str):
        if not self.on:
            return _NULL
        return _Group(self, name)

    # -- frames -------------------------------------------------------------------------
    def camera(self, wait_s: float, frame_age_s: Optional[float]) -> None:
        """From the main loop, just before step(): how long it waited for the
        camera and how old the frame was."""
        if not self.on:
            return
        self._pending["wait_camera_ms"] = wait_s * 1000.0
        if frame_age_s is not None:
            self._pending["frame_age_ms"] = frame_age_s * 1000.0

    def begin_step(self) -> None:
        if not self.on:
            return
        self._step_t0 = self.clock()
        self._cur = {}
        self._group = ""

    def end_step(self, t_s: float, has_frame: bool, detections: int = 0) -> None:
        if not self.on or self._step_t0 is None:
            return
        t1 = self.clock()
        step = (t1 - self._step_t0) * 1000.0
        row: Dict[str, float] = {"frame": self._frames, "t_s": t_s,
                                 "frame_age_ms": self._pending.get("frame_age_ms", float("nan")),
                                 "wait_camera_ms": self._pending.get("wait_camera_ms", float("nan")),
                                 "loop_ms": (float("nan") if self._prev_step_t0 is None
                                             else (self._step_t0 - self._prev_step_t0) * 1000.0),
                                 "step_ms": step}
        total = 0.0
        for s in STEP_STAGES:
            v = self._cur.get(s, 0.0) * 1000.0
            row[s + "_ms"] = v
            total += v
        row["other_ms"] = max(0.0, step - total)
        row["detections"] = detections
        self._prev_step_t0 = self._step_t0
        self._step_t0 = None
        self._pending = {}
        self._cur = {}
        self._frames += 1
        if not has_frame:
            return                      # no camera frame: nothing to time
        if self.keep_rows:
            self.rows.append(row)
        if self.on_row is not None:
            self.on_row(row)


TIMER = StageTimer()
