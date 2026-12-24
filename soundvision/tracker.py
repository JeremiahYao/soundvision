"""Follows detections across frames so we can measure how fast things close in.

Simple greedy IoU matching with a centre-distance fallback. Each track keeps
a short history of (time, forward, lateral) so closing speed and time to
collision come from a straight-line fit over the last ~0.8 s.
"""
from __future__ import annotations

import math
from collections import deque
from typing import Dict, List, Optional, Tuple

from .types import Detection

# Classes that may swap labels between frames (e.g. car/truck/bus).
_VEHICLES = {2, 3, 5, 7}


def iou(a, b) -> float:
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def _compatible(c1: int, c2: int) -> bool:
    return c1 == c2 or (c1 in _VEHICLES and c2 in _VEHICLES)


def fit_slope(points: List[Tuple[float, float]]) -> Optional[float]:
    """Least-squares slope of value over time, or None with too few points."""
    if len(points) < 3:
        return None
    t0 = points[0][0]
    ts = [p[0] - t0 for p in points]
    vs = [p[1] for p in points]
    n = len(ts)
    mt, mv = sum(ts) / n, sum(vs) / n
    var = sum((t - mt) ** 2 for t in ts)
    if var < 1e-4:
        return None
    return sum((t - mt) * (v - mv) for t, v in zip(ts, vs)) / var


class Track:
    def __init__(self, tid: int, det: Detection, now: float):
        self.id = tid
        self.det = det
        self.class_id = det.class_id
        self.hits = 1
        self.first_seen = now
        self.last_seen = now
        self.history: deque = deque(maxlen=30)  # (t, forward, lateral)
        self.widths: deque = deque(maxlen=20)   # (t, box width in pixels)
        # (t, box height in pixels) for every frame the track is seen, also
        # while it is still too far away to have a distance (sizes, size_ttc)
        self.sizes: deque = deque(maxlen=30)
        self._smoothed: Optional[Tuple[float, float]] = None

    def update(self, det: Detection, now: float) -> None:
        self.det = det
        self.class_id = det.class_id
        self.hits += 1
        self.last_seen = now

    def add_position(self, now: float, forward: float, lateral: float,
                     alpha: float = 0.5) -> Tuple[float, float]:
        """Store a measured position; returns the lightly smoothed position."""
        if self._smoothed is None:
            self._smoothed = (forward, lateral)
        else:
            f0, l0 = self._smoothed
            self._smoothed = (f0 + alpha * (forward - f0), l0 + alpha * (lateral - l0))
        self.history.append((now, forward, lateral))
        return self._smoothed

    def _recent(self, window_s: float):
        if not self.history:
            return []
        t_end = self.history[-1][0]
        return [p for p in self.history if t_end - p[0] <= window_s]

    def closing_speed(self, window_s: float = 0.8) -> float:
        """Metres per second the object is getting closer (0 if unknown)."""
        pts = self._recent(window_s)
        slope = fit_slope([(t, f) for t, f, _ in pts])
        return 0.0 if slope is None else -slope

    def lateral_speed(self, window_s: float = 0.8) -> float:
        pts = self._recent(window_s)
        slope = fit_slope([(t, l) for t, _, l in pts])
        return 0.0 if slope is None else slope

    def span(self, window_s: float = 0.8) -> float:
        """How long the distances that closing_speed() fits cover (s)."""
        pts = self._recent(window_s)
        return pts[-1][0] - pts[0][0] if pts else 0.0

    def add_size(self, now: float, height_px: float) -> None:
        self.sizes.append((now, max(height_px, 1.0)))

    def size_ttc(self, min_span_s: float, window_s: float = 0.8) -> float:
        """Time to collision from how fast the box height has grown over the
        last window_s (over at least min_span_s), or inf. Unlike looming_ttc
        it works on small, far boxes too: it needs no distance and no minimum
        width, so it has the whole life of the track, not only the part
        within range."""
        if not self.sizes:
            return float("inf")
        t_end = self.sizes[-1][0]
        pts = [(t, math.log(h)) for t, h in self.sizes if t_end - t <= window_s]
        if len(pts) < 3 or pts[-1][0] - pts[0][0] < min_span_s:
            return float("inf")
        slope = fit_slope(pts)
        if slope is None or slope <= 0.0:
            return float("inf")
        return 1.0 / slope

    def size_ttc_now(self, window_s: float = 0.8) -> float:
        """Time to collision at the latest box, from the box height over the
        last window_s (three boxes are enough), or inf. The height is
        proportional to 1 / distance, so for something closing at a steady
        speed 1 / height falls along a straight line, which reaches zero at
        contact: this fits that line. (A straight line through log(height), as
        size_ttc uses, lags behind: it read 1.4 s where it was really 1.2 s.)"""
        if not self.sizes:
            return float("inf")
        t_end = self.sizes[-1][0]
        pts = [(t, 1.0 / h) for t, h in self.sizes if t_end - t <= window_s and h > 0]
        slope = fit_slope(pts)
        if slope is None or slope >= 0.0:
            return float("inf")
        n = len(pts)
        mt = sum(t for t, _ in pts) / n
        mv = sum(v for _, v in pts) / n
        now_v = mv + slope * (t_end - mt)        # the fitted line at the latest box
        if now_v <= 0.0:
            return 0.0
        return now_v / -slope

    def add_width(self, now: float, width_px: float) -> None:
        self.widths.append((now, max(width_px, 1.0)))

    def looming_ttc(self, window_s: float = 0.6, min_width_px: float = 50.0) -> float:
        """Time to collision from how fast the box grows (works even when the
        object's feet are out of view). inf when not growing or too small."""
        ws = self.widths
        if not ws or ws[-1][1] < min_width_px:
            return float("inf")
        t_end = ws[-1][0]
        pts = [(t, math.log(w)) for t, w in ws if t_end - t <= window_s]
        slope = fit_slope(pts)
        if slope is None or slope < 0.08:
            return float("inf")
        return 1.0 / slope


class Tracker:
    def __init__(self, max_age_s: float = 0.5, iou_min: float = 0.2):
        self.max_age_s = max_age_s
        self.iou_min = iou_min
        self.tracks: Dict[int, Track] = {}
        self._next_id = 1

    def update(self, dets: List[Detection], now: float, frame_diag: float = 800.0) -> List[Track]:
        """Match detections to tracks. Returns tracks seen in this frame."""
        pairs = []
        for tid, tr in self.tracks.items():
            for di, d in enumerate(dets):
                if not _compatible(tr.class_id, d.class_id):
                    continue
                score = iou(tr.det.box, d.box)
                if score < self.iou_min:
                    # fallback: centres close together (fast motion, small boxes)
                    (cx1, cy1), (cx2, cy2) = tr.det.center, d.center
                    dist = math.hypot(cx1 - cx2, cy1 - cy2)
                    size = max(tr.det.width, tr.det.height, d.width, d.height, 1.0)
                    if dist < 0.5 * size and dist < 0.15 * frame_diag:
                        score = 0.01 + 0.19 * (1 - dist / (0.5 * size))
                    else:
                        continue
                pairs.append((score, tid, di))
        pairs.sort(reverse=True)
        used_t, used_d = set(), set()
        seen: List[Track] = []
        for score, tid, di in pairs:
            if tid in used_t or di in used_d:
                continue
            used_t.add(tid)
            used_d.add(di)
            tr = self.tracks[tid]
            tr.update(dets[di], now)
            seen.append(tr)
        for di, d in enumerate(dets):
            if di in used_d:
                continue
            tr = Track(self._next_id, d, now)
            self._next_id += 1
            self.tracks[tr.id] = tr
            seen.append(tr)
        for tid in [t for t, tr in self.tracks.items() if now - tr.last_seen > self.max_age_s]:
            del self.tracks[tid]
        return seen
