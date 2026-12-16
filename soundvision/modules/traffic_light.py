"""Traffic light colour from the detector's "traffic light" boxes.

Safety rules from the design document:
  * colour must agree across several frames before it is spoken
  * say "appears red/green", and "unclear" when the colour cannot be read
  * never say it is safe to cross
  * never say green while red was seen in the last 3 frames
"""
from __future__ import annotations

from collections import Counter, deque
from typing import List, Optional, Sequence, Tuple

import numpy as np

from ..config import ModuleConfig
from ..types import TRAFFIC_LIGHT_ID, ModuleEvent, Priority


def _hue_colour(hue_deg: float) -> Optional[str]:
    """Colour name for a lamp hue in degrees (0-360), or None if ambiguous.

    Measured on 1,187 real traffic light crops: red lamps sit at 328-1 deg
    (pinkish on camera), amber at 17-60 deg, green at 164-211 deg (LED and
    Singapore pedestrian greens look cyan). 8-20 deg could be a deep amber or
    an orange-ish red, so it is left to the lamp's position to decide."""
    h = hue_deg % 360.0
    if h >= 300.0 or h < 8.0:
        return "red"
    if 8.0 <= h < 20.0:
        return "red_or_amber"
    if 20.0 <= h <= 65.0:
        return "amber"
    if 140.0 <= h <= 212.0:
        return "green"
    return None                               # yellow-green, blue, purple: not a lamp colour


def _lamp_hue(crop_bgr: np.ndarray, mask: np.ndarray) -> Tuple[Optional[float], float]:
    """(hue in degrees, consistency 0-1) of the pixels in `mask`.

    The most strongly coloured pixels count most (chroma squared): a lit LED
    is often a white core with its colour in a thin ring, and an over-exposed
    red core can look yellowish."""
    px = crop_bgr[mask].astype(np.float64)
    if px.shape[0] < 2:
        return None, 0.0
    b, g, r = px[:, 0], px[:, 1], px[:, 2]
    c = px.max(axis=1) - px.min(axis=1)
    a1 = r - 0.5 * (g + b)                    # opponent colour axes: hue as an angle
    a2 = (np.sqrt(3.0) / 2.0) * (g - b)
    w = c * c
    if float(w.sum()) <= 0.0:
        return None, 0.0
    hue = float(np.degrees(np.arctan2(np.sum(w * a2), np.sum(w * a1))) % 360.0)
    norm = np.hypot(a1, a2) + 1e-9
    consistency = float(np.hypot(np.sum(w * a1 / norm), np.sum(w * a2 / norm)) / np.sum(w))
    return hue, consistency


# Green readings above this hue could be bright blue sky or a washed-out housing.
GREEN_MAX_HUE = 200.0


def classify_light(crop_bgr: np.ndarray) -> Optional[str]:
    """'red', 'amber', 'green' or None from a crop around one traffic light.

    1. The lit lamp is found by its colour, not its brightness: its coloured
       ring is far more saturated than sky, white walls or a grey housing,
       which are often just as bright.
    2. Coloured patches that fill a corner of the box, fill much of it, or
       are long and thin are background (signage, trees, buildings, poles):
       the lamp is inside the signal head, away from the box corners.
    3. The hue comes from the lamp's most strongly coloured pixels. Blue,
       purple and yellow-green (sky, foliage) are not lamp colours.
    4. On an upright signal head the colour must match where the lamp is:
       red near the top, amber in the middle, green near the bottom
       (Singapore vehicle and pedestrian signals). A mismatch means the
       reading is not trusted, and a hue between red and amber is decided by
       position.
    Returns None ("unclear") rather than guess. See tools/bench_modules.py:
    on 1,484 real traffic light crops 91% right, the rest unclear, none wrong;
    it never said green for a light that was not green.
    """
    import cv2

    if crop_bgr is None or crop_bgr.size == 0 or min(crop_bgr.shape[:2]) < 4:
        return None
    H, W = crop_bgr.shape[:2]
    px = crop_bgr.astype(np.float32)
    v = px.max(axis=2)
    chroma = v - px.min(axis=2)
    if H >= 12 and W >= 6:
        chroma = cv2.GaussianBlur(chroma, (3, 3), 0)
    cmax = float(np.percentile(chroma, 99.5))
    if cmax < 40:
        return None                           # nothing strongly coloured: no lit lamp
    mask = ((chroma >= 0.5 * cmax) & (v >= 60)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE,
                            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    n, lab, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
    cands: List[Tuple[float, str, float]] = []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if area > 0.45 * H * W or area < max(2, 0.003 * H * W):
            continue                          # fills the box (background) or a speck
        left, top, right, bottom = x == 0, y == 0, x + w == W, y + h == H
        if (left + top + right + bottom) >= 3 and area > 0.20 * H * W:
            continue                          # wraps round the box: background
        if (left or right) and (top or bottom) and area > 0.02 * H * W:
            continue                          # fills a corner of the box: background
        if area >= 12 and max(w, h) > 3.5 * min(w, h):
            continue                          # long and thin: a pole or edge, not a lamp
        m = lab == i
        hue, consistency = _lamp_hue(crop_bgr, m)
        if hue is None or consistency < 0.7:
            continue                          # mixed colours: not one lit lamp
        colour = _hue_colour(hue)
        if colour is None or (colour == "green" and hue > GREEN_MAX_HUE):
            continue
        cands.append((float(chroma[m].sum()) * float(v[m].mean()), colour, cents[i][1] / H))
    if not cands:
        return None
    cands.sort(reverse=True)
    score, colour, cy = cands[0]
    family = lambda c: "red" if c == "red_or_amber" else c
    if any(family(c) != family(colour) and sc > 0.5 * score for sc, c, _ in cands[1:]):
        return None                           # two different colours lit about equally
    upright = H >= 1.4 * W
    if colour == "red_or_amber":
        if not upright:
            return None
        return "red" if cy < 0.40 else ("amber" if cy < 0.62 else None)
    if upright:
        if colour == "red" and cy > 0.55:
            return None
        if colour == "green" and cy < 0.45:
            return None
        if colour == "amber" and not (0.20 < cy < 0.75):
            return None
    return colour


# Smallest signal head (box height in pixels) whose colour is read. The colour
# check is still mostly right at 8 px and says "unclear" rather than guess.
MIN_BOX_PX = 8


class TrafficLightModule:
    def __init__(self, cfg: ModuleConfig, forget_s: float = 3.0):
        self.cfg = cfg
        self.forget_s = forget_s
        self.window: deque = deque(maxlen=cfg.light_window)
        self.announced: Optional[str] = None
        self.last_seen = -1e9
        self.said_unclear = False

    def _pick(self, tracks, frame_w: int):
        best, best_area = None, 0.0
        for tr in tracks:
            if tr.class_id != TRAFFIC_LIGHT_ID:
                continue
            x1, y1, x2, y2 = tr.det.box
            cx = (x1 + x2) / 2.0
            if not (0.15 * frame_w < cx < 0.85 * frame_w):
                continue  # only lights roughly ahead
            area = (x2 - x1) * (y2 - y1)
            if (y2 - y1) >= MIN_BOX_PX and area > best_area:
                best, best_area = tr, area
        return best

    def update(self, tracks: Sequence, frame_bgr: np.ndarray, now: float) -> Optional[ModuleEvent]:
        H, W = frame_bgr.shape[:2]
        tr = self._pick(tracks, W)
        if tr is None:
            if now - self.last_seen > self.forget_s:
                self.window.clear()
                self.announced = None
                self.said_unclear = False
            return None
        self.last_seen = now
        x1, y1, x2, y2 = (int(round(v)) for v in tr.det.box)
        crop = frame_bgr[max(0, y1):min(H, y2), max(0, x1):min(W, x2)]
        self.window.append(classify_light(crop))
        if len(self.window) < self.cfg.light_agree:
            return None
        votes = Counter(c for c in self.window if c is not None)
        if votes:
            colour, n = votes.most_common(1)[0]
            if n >= self.cfg.light_agree:
                recent = list(self.window)[-3:]
                if colour == "green" and "red" in recent:
                    return None               # never say green while red was just seen
                if colour != self.announced:
                    self.announced = colour
                    self.said_unclear = False
                    return ModuleEvent(key="traffic_light",
                                       fragments=["traffic light", f"appears {colour}"],
                                       priority=Priority.INFO)
                return None
        if len(self.window) == self.window.maxlen and not self.said_unclear and self.announced is None:
            self.said_unclear = True
            return ModuleEvent(key="traffic_light", fragments=["traffic light", "unclear"],
                               priority=Priority.INFO)
        return None
