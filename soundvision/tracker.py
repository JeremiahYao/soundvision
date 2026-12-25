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


# How far (as a share of the value) a box may be from the line through the
# others and still count (steady_line). A real approach's 1 / height is a
# straight line; the messy camera's wobble moves it by up to about 6%.
STEADY_TOL = 0.10

# A distance this share further than the smoothed one expects is left out of
# it, once (Track.add_position).
FARTHER_JUMP = 0.25

# How far a box's height x distance may be from the track's usual value
# (Track.steady_sizes). The messy camera's wobble moves it by up to about 8%.
SIZE_K_TOL = 0.12


def steady_line(points: List[Tuple[float, float]], tol: float = STEADY_TOL) -> Optional[Tuple[float, float]]:
    """(slope, intercept) of a straight line through the points that agree with
    each other, or None. A first line that a few wild points can't move (the
    median of the slopes between every two points, Theil-Sen); the points
    within tol of it; then the ordinary least-squares line through those.
    None with fewer than 3 points that agree, or with fewer than half of them
    agreeing: then there is no steady trend to trust."""
    if len(points) < 3:
        return None
    t0 = points[0][0]
    pts = [(t - t0, v) for t, v in points]
    slopes = [(b[1] - a[1]) / (b[0] - a[0]) for i, a in enumerate(pts) for b in pts[i + 1:]
              if b[0] - a[0] > 1e-9]
    if not slopes:
        return None
    m = _median(slopes)
    c = _median([v - m * t for t, v in pts])
    keep = [(t, v) for t, v in pts if abs(v - (m * t + c)) <= tol * max(abs(m * t + c), 1e-12)]
    if len(keep) < 3 or 2 * len(keep) < len(pts):
        return None
    slope = fit_slope(keep)
    if slope is None:
        return None
    n = len(keep)
    mt = sum(t for t, _ in keep) / n
    mv = sum(v for _, v in keep) / n
    return slope, mv - slope * mt - slope * t0


def _median(xs: List[float]) -> float:
    xs = sorted(xs)
    n = len(xs)
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])


def median_slope(points: List[Tuple[float, float]]) -> Optional[float]:
    """The median of the slopes between every two points (Theil-Sen), or None
    with too few points (as fit_slope)."""
    if len(points) < 3 or points[-1][0] - points[0][0] < 1e-2:
        return None
    slopes = [(b[1] - a[1]) / (b[0] - a[0]) for i, a in enumerate(points) for b in points[i + 1:]
              if b[0] - a[0] > 1e-9]
    return _median(slopes) if slopes else None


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
        self.prev_box = None           # the box before det's (Tracker.update)
        self.class_id = det.class_id
        self.hits = 1
        self.first_seen = now
        self.last_seen = now
        self.history: deque = deque(maxlen=30)  # (t, forward, lateral)
        self.widths: deque = deque(maxlen=20)   # (t, box width in pixels)
        # (t, box height in pixels) for every frame the track is seen, also
        # while it is still too far away to have a distance (sizes, size_ttc)
        self.sizes: deque = deque(maxlen=30)
        # (t, box height x the distance of its bottom edge, or None): the same
        # for every box of something rigid, whatever its distance (size_ttc_now)
        self.size_k: deque = deque(maxlen=30)
        self._smoothed: Optional[Tuple[float, float]] = None
        self._skipped_farther = False

    def update(self, det: Detection, now: float) -> None:
        self.prev_box = self.det.box
        self.det = det
        self.class_id = det.class_id
        self.hits += 1
        self.last_seen = now

    def add_position(self, now: float, forward: float, lateral: float,
                     alpha: float = 0.5) -> Tuple[float, float]:
        """Store a measured position; returns the lightly smoothed position.

        The smoothed distance first moves on by the closing speed since the
        last distance, then takes alpha of the new one: without that, something
        closing steadily read a frame further away than it was (alpha 0.5),
        which made a "stop" from urgent_distance_m a frame late when the
        distances wobble (messy camera, docs/messy_camera_progress.md)."""
        if self._smoothed is None:
            self._smoothed = (forward, lateral)
        else:
            f0, l0 = self._smoothed
            if self.history:
                # (over at most half a second, and never past the user: after
                # a gap, or with an odd closing speed, it overshot below zero)
                dt = min(max(0.0, now - self.history[-1][0]), 0.5)
                f0 = max(f0 - self.closing_speed() * dt, 0.0)
            if forward > f0 * (1.0 + FARTHER_JUMP) and not self._skipped_farther and len(self.history) >= 2:
                # One distance much further than expected: a box whose bottom
                # edge jumped up for a frame. Leave it out of the smoothed
                # distance (it stays in history, for closing_speed's median):
                # it made the distance read 0.6 m too far for three frames.
                # Never one that is closer, and never two in a row, so
                # something that really is further away still reads so.
                self._skipped_farther = True
                self._smoothed = (f0, l0 + alpha * (lateral - l0))
                self.history.append((now, forward, lateral))
                return self._smoothed
            self._skipped_farther = False
            self._smoothed = (f0 + alpha * (forward - f0), l0 + alpha * (lateral - l0))
        self.history.append((now, forward, lateral))
        return self._smoothed

    def _recent(self, window_s: float):
        if not self.history:
            return []
        t_end = self.history[-1][0]
        return [p for p in self.history if t_end - p[0] <= window_s]

    def closing_speed(self, window_s: float = 0.8) -> float:
        """Metres per second the object is getting closer (0 if unknown): the
        median of the speeds between every two distances (Theil-Sen), so that
        a few distances from a box whose bottom edge jumped can't move it,
        as they move a least-squares line (docs/messy_camera_progress.md)."""
        pts = self._recent(window_s)
        slope = median_slope([(t, f) for t, f, _ in pts])
        return 0.0 if slope is None else -slope

    def lateral_speed(self, window_s: float = 0.8) -> float:
        pts = self._recent(window_s)
        slope = fit_slope([(t, l) for t, _, l in pts])
        return 0.0 if slope is None else slope

    def span(self, window_s: float = 0.8) -> float:
        """How long the distances that closing_speed() fits cover (s)."""
        pts = self._recent(window_s)
        return pts[-1][0] - pts[0][0] if pts else 0.0

    def add_size(self, now: float, height_px: float, foot_m: Optional[float] = None) -> None:
        """foot_m: the distance of the box's bottom edge on the ground, if known."""
        h = max(height_px, 1.0)
        self.sizes.append((now, h))
        self.size_k.append((now, h * foot_m if foot_m is not None and foot_m > 0.0 else None))

    def clear_sizes(self) -> None:
        self.sizes.clear()
        self.size_k.clear()

    def steady_sizes(self, window_s: float = 0.8) -> List[Tuple[float, float]]:
        """The (t, height) of the last window_s, without the boxes whose height
        jumped. The height of something rigid is proportional to 1 / distance,
        so height x the distance of its bottom edge is the same for every box
        (462 for an adult in the simulator, from 6 m to 1.2 m). A box whose top
        edge jumps (the detector finds a different top, a raised arm) changes
        its height and not its bottom: the product moves by the whole jump.
        One that differs from the median of the window by more than SIZE_K_TOL
        is left out. Needs three boxes with a distance to judge; otherwise all
        are kept."""
        if not self.sizes:
            return []
        t_end = self.sizes[-1][0]
        pts = [(t, h) for t, h in self.sizes if t_end - t <= window_s]
        ks = {t: k for t, k in self.size_k if t_end - t <= window_s and k is not None}
        if len(ks) < 3:
            return pts
        med = _median(list(ks.values()))
        return [(t, h) for t, h in pts if t not in ks or abs(ks[t] / med - 1.0) <= SIZE_K_TOL]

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
        size_ttc uses, lags behind: it read 1.4 s where it was really 1.2 s.)

        The line is fitted to the boxes that agree with each other
        (steady_line): a real camera's box often jumps for a frame (the top
        to a different height, two people as one box), and one such box made
        an ordinary fit say "contact in 1.3 s" for a person standing still or
        walking past (docs/messy_camera_progress.md). Boxes whose top jumped
        are left out first (steady_sizes)."""
        if not self.sizes:
            return float("inf")
        t_end = self.sizes[-1][0]
        pts = [(t, 1.0 / h) for t, h in self.steady_sizes(window_s) if h > 0]
        line = steady_line(pts)
        if line is None:
            return float("inf")
        slope, now_v = line[0], line[0] * t_end + line[1]  # the fitted line at the latest box
        if slope >= 0.0:
            return float("inf")
        if now_v <= 0.0:
            return 0.0
        return now_v / -slope

    def size_closing_speed(self, forward_m: float, window_s: float = 0.8) -> Optional[float]:
        """The closing speed the box height says (m/s, 0 or less: not closing),
        at forward_m, or None if it can't say (fewer than three steady boxes).
        Like size_ttc_now: forward_m x the relative rate 1 / height shrinks."""
        if not self.sizes:
            return None
        t_end = self.sizes[-1][0]
        line = steady_line([(t, 1.0 / h) for t, h in self.steady_sizes(window_s) if h > 0])
        if line is None:
            return None
        now_v = line[0] * t_end + line[1]
        if now_v <= 0.0:
            return None
        return forward_m * -line[0] / now_v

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


def _same_but_one_edge(a, b) -> bool:
    """The same sides and the same top or bottom, the other edge moved: a real
    detector's box whose top (or bottom) jumped for a frame. Its overlap can
    be too small to match, and a new track has no history: a "stop" a frame
    late (messy camera, docs/messy_camera_progress.md)."""
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    inter = min(ax2, bx2) - max(ax1, bx1)
    union = max(ax2, bx2) - min(ax1, bx1)
    if union <= 0.0 or inter < 0.7 * union:
        return False
    h = max(ay2 - ay1, by2 - by1, 1.0)
    return abs(ay2 - by2) < 0.1 * h or abs(ay1 - by1) < 0.1 * h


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
                if score < self.iou_min and tr.prev_box is not None:
                    # The latest box can be one whose edges jumped for a
                    # frame; the one before it may still match (messy
                    # camera: a lost track starts again with no history).
                    score = max(score, 0.9 * iou(tr.prev_box, d.box))
                if score < self.iou_min:
                    # fallback: centres close together (fast motion, small boxes)
                    (cx1, cy1), (cx2, cy2) = tr.det.center, d.center
                    dist = math.hypot(cx1 - cx2, cy1 - cy2)
                    size = max(tr.det.width, tr.det.height, d.width, d.height, 1.0)
                    if dist < 0.5 * size and dist < 0.15 * frame_diag:
                        score = 0.01 + 0.19 * (1 - dist / (0.5 * size))
                    elif _same_but_one_edge(tr.det.box, d.box):
                        score = 0.01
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
