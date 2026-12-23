"""Zebra crossing and steps, found in a bird's-eye view of the ground.

The camera image is warped so the ground in front of the user looks like a
map (x = left/right, y = distance, far at the top). In that view:

  * a zebra crossing is a row of wide bright bands repeating every ~1 m;
  * steps are several strong straight edges across the walking corridor,
    spaced like stair treads (~0.2-0.6 m).

Detected people, bikes etc. are painted out first so their legs and wheels
do not look like stair edges ("obstacle masking").
"""
from __future__ import annotations

import copy
import threading
import time
from collections import deque
from typing import List, Optional, Sequence, Tuple

import numpy as np

from ..config import CorridorConfig, ModuleConfig
from ..geometry import GroundModel
from ..types import ModuleEvent, Priority

BEV_FORWARD = (1.0, 7.0)     # metres shown in the bird's-eye view
BEV_HALF_WIDTH = 2.0
BEV_SIZE = (160, 240)        # (width, height) pixels -> 2.5 cm per pixel
M_PER_PX = (BEV_FORWARD[1] - BEV_FORWARD[0]) / BEV_SIZE[1]


def bird_eye(gray: np.ndarray, ground: GroundModel, mask_boxes: Sequence = ()) -> Optional[np.ndarray]:
    import cv2

    Hm = ground.bev_homography(BEV_FORWARD, BEV_HALF_WIDTH, BEV_SIZE)
    if Hm is None:
        return None
    img = gray
    if mask_boxes:
        img = gray.copy()
        fill = int(np.median(gray))
        for (x1, y1, x2, y2) in mask_boxes:
            img[max(0, int(y1)):int(y2) + 1, max(0, int(x1)):int(x2) + 1] = fill
    bev = cv2.warpPerspective(img, Hm, BEV_SIZE, flags=cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    # rows/cols that fall outside the camera image come out black; mark them
    valid = cv2.warpPerspective(np.full_like(gray, 255), Hm, BEV_SIZE,
                                flags=cv2.INTER_NEAREST, borderValue=0) > 0
    bev = bev.astype(np.float32)
    bev[~valid] = np.nan
    return bev


def _row_forward(row: int) -> float:
    """Forward distance (m) of a bird's-eye row (row 0 = far edge)."""
    return BEV_FORWARD[1] - (row + 0.5) * M_PER_PX


def zebra_score(bev: np.ndarray, lateral_half: float = 1.5) -> Tuple[bool, float, Optional[float]]:
    """(is_zebra, strength, distance to nearest stripe)."""
    W = bev.shape[1]
    span = int(lateral_half / BEV_HALF_WIDTH * W / 2)
    c0, c1 = W // 2 - span, W // 2 + span
    band = bev[:, c0:c1]
    valid_rows = np.sum(np.isfinite(band), axis=1) > 0.8 * (c1 - c0)
    if valid_rows.sum() < 80:
        return False, 0.0, None
    rows = np.where(valid_rows)[0]
    band = band[rows]
    hi = np.nanpercentile(band, 75)
    lo = np.nanpercentile(band, 25)
    if hi - lo < 35:  # not enough contrast between paint and road
        return False, 0.0, None
    thresh = (hi + lo) / 2.0
    white_frac = np.nanmean(band > thresh, axis=1)   # per row: how much of the width is bright
    stripe_rows = white_frac > 0.6                    # bright across most of the width
    gap_rows = white_frac < 0.25
    profile = white_frac - white_frac.mean()
    if np.std(profile) < 0.15:
        return False, 0.0, None
    # autocorrelation peak at a stripe period of 0.8-1.6 m
    ac = np.correlate(profile, profile, mode="full")[len(profile) - 1:]
    ac = ac / (ac[0] + 1e-9)
    lag_lo, lag_hi = int(0.8 / M_PER_PX), int(1.6 / M_PER_PX)
    if lag_hi >= len(ac):
        return False, 0.0, None
    seg = ac[lag_lo:lag_hi]
    strength = float(seg.max())
    # count separate bright bands
    edges = np.diff(stripe_rows.astype(int))
    n_stripes = int(np.sum(edges == 1)) + int(stripe_rows[0])
    ok = strength > 0.35 and n_stripes >= 3 and gap_rows.sum() > 10
    nearest = None
    if ok:
        idx = np.where(stripe_rows)[0]
        nearest = _row_forward(int(rows[idx.max()]))
    return ok, strength, nearest


# Edge directions tried: stairs are often met at an angle, not square-on.
_EDGE_ANGLES = np.radians(np.arange(-35.0, 35.1, 5.0))


def step_edges(bev: np.ndarray, corridor_half: float, camera_height: float = 1.3) -> List[float]:
    """Distances of straight edges running across the walking corridor."""
    return step_edges_signed(bev, corridor_half, camera_height)[0]


def step_edges_signed(bev: np.ndarray, corridor_half: float,
                      camera_height: float = 1.3) -> Tuple[List[float], List[int]]:
    """Distances of straight edges running across the walking corridor, and
    for each edge +1 if the ground gets brighter beyond it, -1 if darker.

    Tries edge directions from -35 to +35 degrees and keeps the one with the
    strongest edges. For each direction the brightness change across the edge
    is averaged along the whole line, so faint edges on plain concrete stand
    out from camera noise and ground texture, while a single dark spot does not.
    Distances are measured at right angles to the edges, from the user's feet.
    """
    import cv2

    W = bev.shape[1]
    span = int(round(corridor_half / M_PER_PX))
    c0, c1 = max(0, W // 2 - span), min(W, W // 2 + span)
    band = bev[:, c0:c1]
    finite = np.isfinite(band)
    if finite.mean() < 0.6:
        return [], []
    b = np.where(finite, band, np.nanmedian(band)).astype(np.float32)
    b = cv2.GaussianBlur(b, (3, 3), 0)
    gy = cv2.Sobel(b, cv2.CV_32F, 0, 1, ksize=3)
    gx = cv2.Sobel(b, cv2.CV_32F, 1, 0, ksize=3)
    ok = cv2.erode(finite.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    rows, cols = np.nonzero(ok)
    if rows.size < 200:
        return [], []
    fwd = BEV_FORWARD[1] - (rows + 0.5) * M_PER_PX
    lat = (cols + c0 + 0.5) * M_PER_PX - BEV_HALF_WIDTH
    gyv, gxv = gy[rows, cols], gx[rows, cols]
    band_px = c1 - c0

    best: Tuple[List[float], List[int]] = ([], [])
    best_strength = 0.0
    for th in _EDGE_ANGLES:
        c, s = np.cos(th), np.sin(th)
        g = -gyv * c + gxv * s                     # change across an edge at this angle
        sigma = 1.4826 * float(np.median(np.abs(g - np.median(g)))) + 1e-3
        p = fwd * c + lat * s                      # distance at right angles to the edge
        p0 = float(p.min())
        idx = ((p - p0) / M_PER_PX).astype(np.int64)
        nb = int(idx.max()) + 1
        cnt = np.bincount(idx, minlength=nb).astype(np.float64)
        tot = np.bincount(idx, weights=g, minlength=nb)
        pos = np.bincount(idx, weights=(g > sigma).astype(np.float64), minlength=nb)
        neg = np.bincount(idx, weights=(g < -sigma).astype(np.float64), minlength=nb)
        full = cnt >= 0.5 * band_px                # the line crosses most of the corridor
        mean = np.where(full, tot / np.maximum(cnt, 1.0), 0.0)
        cover = np.where(full, np.maximum(pos, neg) / np.maximum(cnt, 1.0), 0.0)
        strength = np.abs(mean)
        noise_floor = 4.0 * sigma / np.sqrt(np.maximum(cnt, 1.0))
        cand = (strength > np.maximum(noise_floor, 6.0)) & (cover > 0.45)
        # Keep the strongest edges, merging any that are closer than an edge
        # can be told apart at that distance. Both sides of a thin painted line
        # or paving joint become one edge, and a blurred far edge stays one edge.
        peaks: List[int] = []
        ci = np.nonzero(cand)[0]
        for i in ci[np.argsort(-strength[ci])]:
            dist_i = p0 + (i + 0.5) * M_PER_PX
            sep = max(0.10, 1.5 * float(_tol(dist_i, camera_height))) / M_PER_PX
            if all(abs(int(i) - j) >= sep for j in peaks):
                peaks.append(int(i))
        total = float(sum(strength[i] for i in peaks))
        if total > best_strength:
            best_strength = total
            peaks.sort()
            best = ([p0 + (i + 0.5) * M_PER_PX for i in peaks],
                    [1 if mean[i] > 0 else -1 for i in peaks])
    return best


# Stair sizes: risers about 0.10-0.20 m, treads about 0.22-0.45 m.
_R_GRID = np.arange(0.10, 0.2051, 0.01)
_D_GRID = np.arange(0.22, 0.4551, 0.01)
_FLAT_S = np.arange(0.10, 1.5001, 0.005)
# Tilt sensor error the fit allows for (after mount calibration, a few degrees at most).
_DELTAS = np.radians(np.arange(-3.0, 3.01, 0.5))
_MAX_STEPS = 11


def _pitch_map(x, h: float, delta):
    """Where a point at ground distance x shows up in a bird's-eye view whose
    tilt is off by `delta` radians."""
    a = np.arctan2(h, x) - delta
    return np.where(a > 0.02, h / np.tan(np.maximum(a, 0.02)), np.inf)


def _pitch_unmap(y, h: float, delta):
    a = np.arctan2(h, y) + delta
    return h / np.tan(a)


def _tol(x, h: float):
    """How far an edge may sit from its prediction: about 2.5 cm close up,
    growing with distance because each camera row covers more ground."""
    x = np.where(np.isfinite(x), x, 0.0)
    return 0.025 + 0.006 * (h * h + x * x) / h


def _weight(x, h: float):
    """Close edges carry more evidence than far ones (they are measured more precisely)."""
    return _tol(1.5, h) / _tol(x, h)


def _nearest(sorted_vals: np.ndarray, queries: np.ndarray) -> np.ndarray:
    """Distance from each query to the nearest value in a sorted 1-D array."""
    i = np.searchsorted(sorted_vals, queries)
    lo = np.clip(i - 1, 0, sorted_vals.size - 1)
    hi = np.clip(i, 0, sorted_vals.size - 1)
    return np.minimum(np.abs(sorted_vals[lo] - queries), np.abs(sorted_vals[hi] - queries))


def _score(groups, f0: float, far: float, h: float):
    """Score hypotheses against observed edges.

    `groups` is a list of (pred, obs, optional): pred is (H, P) predicted
    positions, ascending in each row, inf when out of view; obs are the
    observed edges (ascending) that those predictions are allowed to explain;
    optional (or None) are extra positions that may explain an edge but are not
    missed if absent (nosing strips). Observed edges nobody explains cost
    points; predicted edges in view that were not seen cost points too. Close
    edges count more than far ones."""
    H = groups[0][0].shape[0]
    s_obs = np.zeros(H)
    n_expl = np.zeros(H, dtype=np.int64)
    unseen = np.zeros(H)
    off = (np.arange(H, dtype=np.float64) * 100.0)[:, None]

    def nearest_rows(p, obs):
        # every row shifted by its own offset so one sorted search covers all rows
        b = np.where(np.isfinite(p), p, 50.0)
        return _nearest((b + off).ravel(), (obs[None, :] + off).ravel()).reshape(H, obs.size)

    for pred, obs, optional in groups:
        finite = np.isfinite(pred)
        big = np.where(finite, pred, 50.0)
        if obs.size:
            d_obs = nearest_rows(pred, obs)
            if optional is not None:
                d_obs = np.minimum(d_obs, nearest_rows(optional, obs))
            explained = d_obs < _tol(obs, h)[None, :]
            n_expl += explained.sum(axis=1)
            s_obs += (np.where(explained, 1.0, -0.7) * _weight(obs, h)[None, :]).sum(axis=1)
            seen = _nearest(obs, big) < _tol(big, h)
        else:
            seen = np.zeros_like(finite)
        in_view = finite & (pred > f0 + 0.05) & (pred < far + 0.1)
        unseen += ((in_view & ~seen) * _weight(big, h)).sum(axis=1)
    return s_obs - 0.4 * unseen, n_expl


def fit_stairs(edges: Sequence[float], camera_height: float, signs: Optional[Sequence[int]] = None):
    """Compare a staircase model with a flat-lines model for the edges.

    A staircase whose first riser is at P0, with tread depth d and riser
    height r, has edges (bottom and top of each riser) at P0 + k*d, at heights
    k*r and (k+1)*r. In the flat-ground bird's-eye view an edge at height z
    shows up at (P0 + k*d) * h / (h - z): rising stairs spread out with
    distance, while flat paint or paving lines stay evenly spaced.

    A small tilt error also spreads lines out with distance, so both models
    are fitted with a tilt error of up to +-3 degrees. Stairs win only when
    they explain the edges clearly better than flat lines seen with a wrong tilt.

    With `signs` (+1 brighter beyond the edge, -1 darker), the staircase must
    also alternate the way real steps do: every riser bottom changes brightness
    one way and every riser top the other way (whichever way the light falls).
    Paving joints and painted lines do not follow that pattern.
    Returns (riser, tread, f0, stair_score, flat_score, edges_explained) or None.
    """
    return _fit_stairs(edges, camera_height, signs, decide_only=False)


def _steps_pass(score: float, flat_score: float, n: int) -> bool:
    return n >= 3 and score >= STEPS_MIN_SCORE and score >= flat_score + STEPS_MARGIN


def _fit_stairs(edges, camera_height: float, signs, decide_only: bool):
    """fit_stairs. With decide_only, work that cannot change looks_like_steps'
    answer is skipped (it runs on every ground check, so it matters on the
    Pi): the flat-lines fit when the staircase fit fails on its own, and the
    rest of the flat-lines fit once flat lines already explain the edges too
    well for stairs to win. The answer, and the distance, stay exactly the
    same; only the flat score returned can then be lower than the full one."""
    if signs is None:
        signs = [0] * len(edges)
    pairs = sorted((x, s) for x, s in zip(edges, signs) if x > 0.5)
    e = np.asarray([x for x, _ in pairs], dtype=np.float64)
    sg = np.asarray([s for _, s in pairs], dtype=np.int64)
    if e.size < 3:
        return None
    h = camera_height
    k = np.arange(_MAX_STEPS)
    rr, dd, de = _STAIR_GRID
    best = None
    starts = []
    for start in range(min(2, e.size - 2)):
        f0 = e[start]
        rest, rsg = e[start + 1:], sg[start + 1:]
        far = float(rest.max())
        starts.append((f0, rest, far))
        # staircase hypotheses: riser k at P0 + k*d, from height k*r to (k+1)*r
        p0 = _pitch_unmap(f0, h, de)[:, None]                    # (H, 1)
        risers = p0 + dd[:, None] * k[None, :]                   # (H, K)
        z_bot = rr[:, None] * k[None, :]
        z_top = z_bot + rr[:, None]

        def seen_at(P, z):
            x = P * h / np.maximum(h - z, 0.05)
            y = np.where(z < h - 0.25, _pitch_map(x, h, de[:, None]), np.inf)
            return np.where(y <= BEV_FORWARD[1], y, np.inf)

        bottoms = seen_at(risers, z_bot)[:, 1:]                  # [0] is f0 itself
        tops = seen_at(risers, z_top)
        # far side of a contrasting nosing strip (3-8 cm deep) on each step edge
        nosing = np.sort(np.concatenate([seen_at(risers + 0.04, z_top),
                                         seen_at(risers + 0.07, z_top)], axis=1), axis=1)
        if sg[start] != 0:
            # f0 is a riser bottom: later bottoms (and nosing far sides) change
            # brightness the same way, riser tops the opposite way
            same = rsg == sg[start]
            groups = [(bottoms, rest[same], nosing), (tops, rest[~same], None)]
        else:
            both = np.sort(np.concatenate([bottoms, tops], axis=1), axis=1)
            groups = [(both, rest, nosing)]
        score, n_expl = _score(groups, f0, far, h)
        i = int(np.argmax(score))
        if best is None or score[i] > best[3]:
            best = (float(rr[i]), float(dd[i]), float(f0), float(score[i]), int(n_expl[i]))
    r, d, f0, sc, n = best
    flat_best = -1e9
    if decide_only and not _steps_pass(sc, flat_best, n):
        return r, d, f0, sc, flat_best, n
    for f0_s, rest, far in starts:
        # flat, evenly spaced lines (paving, paint) seen with a tilt error
        for fs, fd, kf in _FLAT_SETS:
            q0 = _pitch_unmap(f0_s, h, fd)
            fx = q0[:, None] + fs[:, None] * kf[None, :]
            fpred = _pitch_map(fx, h, fd[:, None])
            fpred = np.where(fpred <= BEV_FORWARD[1], fpred, np.inf)
            fscore, _ = _score([(fpred, rest, None)], f0_s, far, h)
            flat_best = max(flat_best, float(fscore.max()))
            if decide_only and not _steps_pass(sc, flat_best, n):
                return r, d, f0, sc, flat_best, n
    return r, d, f0, sc, flat_best, n


def _flat_sets():
    """Flat-line spacings in three bands, each with only as many lines as can be in view."""
    out = []
    for lo, hi in ((0.10, 0.25), (0.25, 0.60), (0.60, 1.5001)):
        band = _FLAT_S[(_FLAT_S >= lo) & (_FLAT_S < hi)]
        fs, fd = np.meshgrid(band, _DELTAS, indexing="ij")
        n_lines = int(np.ceil((BEV_FORWARD[1] - 0.5) / lo)) + 1
        out.append((fs.ravel(), fd.ravel(), np.arange(1, n_lines + 1)))
    return out


# The hypothesis grids are the same for every check: built once.
_STAIR_GRID = tuple(a.ravel() for a in np.meshgrid(_R_GRID, _D_GRID, _DELTAS, indexing="ij"))
_FLAT_SETS = _flat_sets()
STEPS_MIN_SCORE = 1.5
STEPS_MARGIN = 0.3


def looks_like_steps(edges: Sequence[float], camera_height: float = 1.3,
                     signs: Optional[Sequence[int]] = None) -> Tuple[bool, Optional[float]]:
    """Steps going up: the edges fit a staircase clearly better than flat lines."""
    fit = _fit_stairs(edges, camera_height, signs, decide_only=True)
    if fit is None:
        return False, None
    r, d, f0, score, flat_score, n = fit
    ok = _steps_pass(score, flat_score, n)
    return ok, (f0 if ok else None)


# Steps are announced when this many of the last checks agree (window, need).
STEPS_PERSIST = (5, 3)


class _Persistence:
    """Needs `need` positives in the last `window` checks."""

    def __init__(self, window: int = 6, need: int = 4):
        self.hist: deque = deque(maxlen=window)
        self.need = need

    def add(self, value: bool) -> bool:
        self.hist.append(value)
        return sum(self.hist) >= self.need

    def clear(self) -> None:
        self.hist.clear()


def distance_words(m: float) -> str:
    if m < 1.5:
        return "very close"
    if m < 3.0:
        return "near"
    return "ahead"


class GroundPatternModule:
    def __init__(self, cfg: ModuleConfig, corridor: CorridorConfig):
        self.cfg = cfg
        self.corridor = corridor
        self._count = 0
        self.zebra = _Persistence(6, 4)
        self.steps = _Persistence(*STEPS_PERSIST)
        self.zebra_on = False
        self.steps_on = False

    def update(self, frame_bgr: np.ndarray, ground: GroundModel, mask_boxes: Sequence,
               now: float) -> List[ModuleEvent]:
        import cv2

        if not self.due():
            return []
        return self.check(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY), ground, mask_boxes, now)

    def due(self) -> bool:
        """Count a frame; True on every ground_check_every-th one."""
        self._count += 1
        return (self._count - 1) % max(1, self.cfg.ground_check_every) == 0

    def check(self, gray: np.ndarray, ground: GroundModel, mask_boxes: Sequence,
              now: float) -> List[ModuleEvent]:
        """One check of a grey frame (the slow part)."""
        bev = bird_eye(gray, ground, mask_boxes)
        events: List[ModuleEvent] = []
        if bev is None:
            return events
        if self.cfg.zebra:
            ok, _, dist = zebra_score(bev)
            stable = self.zebra.add(ok)
            if stable and not self.zebra_on:
                self.zebra_on = True
                frag = ["zebra crossing", distance_words(dist) if dist else "ahead"]
                events.append(ModuleEvent(key="zebra", fragments=frag, priority=Priority.INFO))
            elif not any(self.zebra.hist):
                self.zebra_on = False
        if self.cfg.steps:
            edges, signs = step_edges_signed(bev, self.corridor.half_width_m + 0.2, ground.h)
            ok, dist = looks_like_steps(edges, ground.h, signs)
            stable = self.steps.add(ok and not self.zebra_on)
            if stable and not self.steps_on:
                self.steps_on = True
                frag = ["steps", distance_words(dist) if dist else "ahead"]
                events.append(ModuleEvent(key="steps", fragments=frag, priority=Priority.INFO))
            elif not any(self.steps.hist):
                self.steps_on = False
        return events


class BackgroundGroundPatterns:
    """GroundPatternModule on its own thread, so the obstacle warnings never
    wait for it (on the Pi 5 one check takes about 90 ms).

    update() has the same signature and returns at once: on a check frame it
    hands the newest frame to the thread (a frame still waiting is replaced, so
    the check always runs on the latest one), and it returns the events of
    checks that finished since the last call, normally one frame later. Almost
    all the work is in numpy and OpenCV calls, which let the main loop run
    alongside. An error in the thread is raised by the next update(), so the
    pipeline switches the feature off as before."""

    def __init__(self, module: GroundPatternModule):
        self.module = module
        self.check_ms: deque = deque(maxlen=5000)     # how long each check took (timing tool)
        self._lock = threading.Lock()
        self._wake = threading.Condition(self._lock)
        self._job = None
        self._busy = False
        self._events: List[ModuleEvent] = []
        self._error: Optional[BaseException] = None
        self._closed = False
        self._thread = threading.Thread(target=self._run, name="ground-patterns", daemon=True)
        self._thread.start()

    def update(self, frame_bgr: np.ndarray, ground: GroundModel, mask_boxes: Sequence,
               now: float) -> List[ModuleEvent]:
        import cv2

        job = None
        if self.module.due():
            # a grey copy of the frame and a snapshot of the tilt: both change on the next frame
            job = (cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY), copy.copy(ground),
                   [tuple(b) for b in mask_boxes], now)
        with self._lock:
            if self._error is not None:
                raise self._error
            out, self._events = self._events, []
            if job is not None:
                self._job = job
                self._wake.notify()
        return out

    def wait_idle(self, timeout: float = 5.0) -> bool:
        """Wait until no check is running or waiting (tests)."""
        end = time.monotonic() + timeout
        with self._lock:
            while (self._busy or self._job is not None) and self._error is None:
                left = end - time.monotonic()
                if left <= 0:
                    return False
                self._wake.wait(min(left, 0.05))
        return True

    def close(self) -> None:
        with self._lock:
            self._closed = True
            self._job = None
            self._wake.notify_all()

    def _run(self) -> None:
        while True:
            with self._lock:
                while self._job is None and not self._closed:
                    self._wake.wait()
                if self._closed:
                    return
                job, self._job, self._busy = self._job, None, True
            t0 = time.perf_counter()
            try:
                events = self.module.check(*job)
            except BaseException as exc:            # reported by the next update()
                with self._lock:
                    self._error, self._busy = exc, False
                    self._wake.notify_all()
                return
            with self._lock:
                self.check_ms.append((time.perf_counter() - t0) * 1000.0)
                self._events.extend(events)
                self._busy = False
                self._wake.notify_all()
