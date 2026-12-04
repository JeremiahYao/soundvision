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


def step_edges(bev: np.ndarray, corridor_half: float) -> List[float]:
    """Forward distances of strong edges running across the walking corridor."""
    import cv2

    W = bev.shape[1]
    span = int(corridor_half / BEV_HALF_WIDTH * W / 2)
    c0, c1 = W // 2 - span, W // 2 + span
    band = bev[:, c0:c1].copy()
    finite = np.isfinite(band)
    if finite.mean() < 0.7:
        return []
    band[~finite] = np.nanmedian(band)
    band = cv2.GaussianBlur(band, (3, 3), 0)
    gy = cv2.Sobel(band, cv2.CV_32F, 0, 1, ksize=3)
    gx = cv2.Sobel(band, cv2.CV_32F, 1, 0, ksize=3)
    strong = (np.abs(gy) > 40) & (np.abs(gy) > 2.0 * np.abs(gx))
    coverage = strong.mean(axis=1)          # how much of the corridor width each row's edge spans
    rows = np.where(coverage > 0.6)[0]
    # merge neighbouring rows into single edges
    edges: List[float] = []
    last = -10
    for r in rows:
        if r - last > 3:
            edges.append(_row_forward(int(r)))
        last = r
    return sorted(edges)


def _stair_grid():
    # Real stairs: risers about 0.10-0.20 m, treads about 0.24-0.40 m.
    r = np.arange(0.10, 0.205, 0.005)
    d = np.arange(0.24, 0.405, 0.005)
    rr, dd = np.meshgrid(r, d, indexing="ij")
    return rr.ravel(), dd.ravel()


_R, _D = _stair_grid()
_FLAT_D = np.arange(0.10, 1.50, 0.004)


def _score(pred: np.ndarray, f0: float, rest: np.ndarray):
    """Score each hypothesis row of predicted edge positions against observed edges."""
    tol = 0.05 + 0.02 * rest                                    # (n,)
    dist = np.abs(pred[:, :, None] - rest[None, None, :])       # (H, P, n)
    explained = dist.min(axis=1) < tol[None, :]                 # (H, n)
    n_expl = explained.sum(axis=1)
    unexplained = rest.size - n_expl
    in_view = np.isfinite(pred) & (pred > f0 + 0.05) & (pred < rest.max() + 0.1)
    seen = dist.min(axis=2) < (0.05 + 0.02 * np.where(np.isfinite(pred), pred, 0.0))
    unseen = (in_view & ~seen).sum(axis=1)
    return n_expl - 0.7 * unexplained - 0.4 * unseen, n_expl


def fit_stairs(edges: Sequence[float], camera_height: float, max_steps: int = 25):
    """Compare a staircase model with a flat-lines model for edges seen in the
    flat-ground bird's-eye view.

    A staircase starting at f0 with tread depth d and riser height r has edges
    (bottom and top of each riser) at forward f0 + k*d and heights k*r and
    (k+1)*r. Seen through the flat-ground view, an edge at height z appears at
    (f0 + k*d) * h / (h - z), so rising stairs spread out with distance, while
    flat paint or paving lines stay evenly spaced.
    Returns (riser, tread, f0, stair_score, flat_score, edges_explained) or None.
    """
    e = np.asarray(sorted(x for x in edges if x > 0.5), dtype=np.float64)
    if e.size < 3:
        return None
    h = camera_height
    best = None
    flat_best = -1e9
    k = np.arange(max_steps)
    for start in range(min(2, e.size - 2)):
        f0 = e[start]
        rest = e[start + 1:]
        # staircase hypotheses
        lvl = np.repeat(k, 2) + np.tile([0, 1], max_steps)     # height level of each edge
        kk = np.repeat(k, 2)
        z = _R[:, None] * lvl[None, :]
        base = f0 + _D[:, None] * kk[None, :]
        pred = np.where(z < h - 0.25, base * h / np.maximum(h - z, 0.05), np.inf)
        pred[:, 0] = np.inf                                     # the first edge is f0 itself
        pred = np.where(pred <= BEV_FORWARD[1], pred, np.inf)
        score, n_expl = _score(pred, f0, rest)
        i = int(np.argmax(score))
        if best is None or score[i] > best[3]:
            best = (float(_R[i]), float(_D[i]), float(f0), float(score[i]), int(n_expl[i]))
        # flat, evenly spaced lines (paving, paint)
        fpred = f0 + _FLAT_D[:, None] * k[None, 1:]
        fpred = np.where(fpred <= BEV_FORWARD[1], fpred, np.inf)
        fscore, _ = _score(fpred, f0, rest)
        flat_best = max(flat_best, float(fscore.max()))
    r, d, f0, sc, n = best
    return r, d, f0, sc, flat_best, n


def looks_like_steps(edges: Sequence[float], camera_height: float = 1.3) -> Tuple[bool, Optional[float]]:
    """Steps going up: the edges fit a staircase clearly better than flat lines."""
    fit = fit_stairs(edges, camera_height)
    if fit is None:
        return False, None
    r, d, f0, score, flat_score, n = fit
    ok = n >= 4 and score >= 3.0 and score >= flat_score + 2.0
    return ok, (f0 if ok else None)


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
        self.steps = _Persistence(6, 4)
        self.zebra_on = False
        self.steps_on = False

    def update(self, frame_bgr: np.ndarray, ground: GroundModel, mask_boxes: Sequence,
               now: float) -> List[ModuleEvent]:
        import cv2

        self._count += 1
        if (self._count - 1) % max(1, self.cfg.ground_check_every) != 0:
            return []
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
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
            ok, dist = looks_like_steps(step_edges(bev, self.corridor.half_width_m + 0.2), ground.h)
            stable = self.steps.add(ok and not self.zebra_on)
            if stable and not self.steps_on:
                self.steps_on = True
                frag = ["steps", distance_words(dist) if dist else "ahead"]
                events.append(ModuleEvent(key="steps", fragments=frag, priority=Priority.INFO))
            elif not any(self.steps.hist):
                self.steps_on = False
        return events
