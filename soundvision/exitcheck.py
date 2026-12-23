"""Did that obstacle leave the ultrasonic beam through its side or its top?

The ultrasonic sensor measures only distance. Walking toward something, the
echo disappears when the thing leaves the beam: through the top for an awning
or a sign at head height (dangerous: the user walks into it a second later),
or through the side for a post beside the path (harmless). perception.py
keeps an obstacle that left the beam for a moment ("hold") so an awning still
gets "stop"; this check decides when that hold can be dropped.

It uses geometry, not appearance. From the last range r and the beam's known
angles, each hypothesis says exactly where the thing must be in the picture:

* side: a post standing on the floor, its inner edge about r sin(a) to the
  left or right and r cos(a) ahead (a = the beam's half-angle, give or take a
  few degrees). In the tilted camera a world-vertical line has a known slant,
  so the check looks for a long edge with that slant at that place.
* top: a horizontal edge across the walking path at the height and distance
  where the beam's top edge is.

The hold is dropped only when there is a clear post-like edge where a side
post would be AND clearly no overhead edge where the top hypothesis puts one.
The overhead edge is looked for in short pieces (12 cm) across the whole
walking corridor, so a hanging sign 0.2 m wide or a thin branch counts as
much as a wide awning. Anything unclear (no picture, too dark, a faint edge,
both edges, neither) keeps the hold: a needless "stop" is better than none
under an awning.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from .geometry import GroundModel

SIDE_ANGLES_DEG = tuple(range(22, 33))     # where a side post leaves the 30 deg beam
POST_HEIGHTS = (0.3, 1.5)                  # the part of a post that is checked (above the cane)
PATH_HALF_M = 0.45                         # half the width across which an overhead edge is looked for
PIECE_M = 0.12                             # ... in pieces this wide (a narrow sign or a branch)
POST_SUPPORT = 0.7                         # share of the post line that must be an edge
AWNING_SUPPORT = 0.3                       # any piece of overhead edge this strong keeps the hold
MIN_SAMPLES = 12


@dataclass
class ExitVerdict:
    side: bool                       # True: drop the hold (a post beside the path)
    post_support: float = 0.0
    awning_support: float = 0.0
    post_where: str = ""
    reason: str = ""


class _Gradients:
    def __init__(self, frame: np.ndarray, scale: float = 0.5):
        import cv2
        g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        g = cv2.resize(g, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        g = cv2.GaussianBlur(g, (3, 3), 0).astype(np.float32)
        self.gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)
        self.gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
        mag = np.abs(self.gx) + np.abs(self.gy)
        self.thr = max(60.0, 4.0 * float(np.median(mag)))
        self.scale = scale
        self.h, self.w = g.shape
        self.contrast = float(np.percentile(g, 95) - np.percentile(g, 5))

    def best_piece(self, p0, p1, n_samples: int, piece: int) -> float:
        """Like support(), but for the best run of `piece` neighbouring samples:
        how strong is the strongest short piece of edge along p0-p1?"""
        s = self.scale
        x0, y0, x1, y1 = p0[0] * s, p0[1] * s, p1[0] * s, p1[1] * s
        dx, dy = x1 - x0, y1 - y0
        length = math.hypot(dx, dy)
        if length < 4:
            return 0.0
        nx, ny = -dy / length, dx / length
        t = np.linspace(0.0, 1.0, n_samples)
        xs, ys = x0 + t * dx, y0 + t * dy
        inside = (xs >= 2) & (xs < self.w - 2) & (ys >= 2) & (ys < self.h - 2)
        best = np.zeros(n_samples, np.float32)
        for off in (-1.0, 0.0, 1.0):
            xi = np.clip(np.round(xs + off * nx).astype(int), 0, self.w - 1)
            yi = np.clip(np.round(ys + off * ny).astype(int), 0, self.h - 1)
            g = self.gx[yi, xi] * nx + self.gy[yi, xi] * ny
            best = np.where(np.abs(g) > np.abs(best), g, best)
        strong = (np.abs(best) > self.thr) & inside
        k = np.ones(piece, np.float32) / piece
        pos = np.convolve((strong & (best > 0)).astype(np.float32), k, mode="valid")
        neg = np.convolve((strong & (best < 0)).astype(np.float32), k, mode="valid")
        return float(max(pos.max(initial=0.0), neg.max(initial=0.0)))

    def support(self, p0, p1, n_samples: int = 40) -> Tuple[float, int]:
        """Share of points along the image segment p0-p1 (full-size pixels)
        that sit on an edge running along the segment, all of one sign."""
        s = self.scale
        x0, y0, x1, y1 = p0[0] * s, p0[1] * s, p1[0] * s, p1[1] * s
        dx, dy = x1 - x0, y1 - y0
        length = math.hypot(dx, dy)
        if length < 4:
            return 0.0, 0
        nx, ny = -dy / length, dx / length
        t = np.linspace(0.0, 1.0, n_samples)
        xs, ys = x0 + t * dx, y0 + t * dy
        inside = (xs >= 2) & (xs < self.w - 2) & (ys >= 2) & (ys < self.h - 2)
        if int(inside.sum()) < MIN_SAMPLES:
            return 0.0, int(inside.sum())
        xs, ys = xs[inside], ys[inside]
        best = np.zeros(len(xs), np.float32)
        for off in (-1.0, 0.0, 1.0):            # allow a pixel either way
            xi = np.clip(np.round(xs + off * nx).astype(int), 0, self.w - 1)
            yi = np.clip(np.round(ys + off * ny).astype(int), 0, self.h - 1)
            g = self.gx[yi, xi] * nx + self.gy[yi, xi] * ny
            best = np.where(np.abs(g) > np.abs(best), g, best)
        strong = np.abs(best) > self.thr
        if not strong.any():
            return 0.0, len(xs)
        sign = np.sign(np.sum(best[strong]))
        return float(np.mean(strong & (np.sign(best) == sign))), len(xs)


def classify_exit(frame: Optional[np.ndarray], ground: GroundModel, range_m: float,
                  sensor_height_m: float, top_edge_rad: float,
                  trace: Optional[list] = None, walked_m: float = 0.0) -> ExitVerdict:
    """ground must already have the current pose (pipeline.step sets it).
    trace, if given, receives (kind, where, (u0, v0), (u1, v1), strength) for
    every line checked (tools/exit_check_photo.py draws them).
    walked_m: how far the user walked between the reading that lost the echo
    and the picture (the loss can come from a reading taken up to a frame
    before it). The post lines are moved that much closer; the overhead edge
    is looked for both where it was and that much closer, so this can only
    make the check keep the hold more, never less, for an awning."""
    if frame is None:
        return ExitVerdict(False, reason="no picture")
    grads = _Gradients(frame)
    if grads.contrast < 25:
        return ExitVerdict(False, reason="picture too flat or dark")
    out = ExitVerdict(False)
    # Every line both hypotheses predict, projected in one go.
    lines, kinds = [], []
    for a_deg in SIDE_ANGLES_DEG:
        a = math.radians(a_deg)
        f, lat = range_m * math.cos(a) - walked_m, range_m * math.sin(a)
        if f < 0.2:
            continue
        for side in (-1.0, 1.0):
            # side: a post's inner edge rising from the floor
            lines.append(((f, side * lat, POST_HEIGHTS[0]), (f, side * lat, POST_HEIGHTS[1])))
            kinds.append(("post", f"{'left' if side < 0 else 'right'} {lat:.2f} m"))
    # top: a horizontal edge across the path where the beam's top edge is
    # (give or take the chest bounce, and up to 0.2 s of walking since the
    # last reading)
    for since in ((0.0, walked_m) if walked_m > 0.0 else (0.0,)):
        for walked in (0.0, 0.06, 0.12, 0.18):
            for d_deg in (-3, -2, -1, 0, 1, 2, 3):
                b = top_edge_rad + math.radians(d_deg)
                f = range_m * (math.cos(b) - walked) - since
                z = sensor_height_m + range_m * math.sin(b)
                if f >= 0.2:
                    lines.append(((f, -PATH_HALF_M, z), (f, PATH_HALF_M, z)))
                    kinds.append(("awning", ""))
    ends = [p for line in lines for p in line]
    u, v, ok = ground.project([p[0] for p in ends], [p[1] for p in ends], [p[2] for p in ends])
    best_post, aw = (0.0, ""), 0.0
    for i, (kind, where) in enumerate(kinds):
        if not (ok[2 * i] and ok[2 * i + 1]):
            continue
        p0, p1 = (u[2 * i], v[2 * i]), (u[2 * i + 1], v[2 * i + 1])
        if kind == "post":
            sup, _ = grads.support(p0, p1)
            if sup > best_post[0]:
                best_post = (sup, where)
        else:
            n = 60
            piece = max(3, int(round(n * PIECE_M / (2 * PATH_HALF_M))))
            sup = grads.best_piece(p0, p1, n, piece)
            aw = max(aw, sup)
        if trace is not None:
            trace.append((kind, where, (float(p0[0]), float(p0[1])), (float(p1[0]), float(p1[1])), sup))
    out.post_support, out.post_where = best_post
    out.awning_support = aw
    out.side = out.post_support >= POST_SUPPORT and aw < AWNING_SUPPORT
    out.reason = ("post beside the path" if out.side else
                  "overhead edge seen" if aw >= AWNING_SUPPORT else "no clear post")
    return out
