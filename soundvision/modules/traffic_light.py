"""Traffic light colour from the detector's "traffic light" boxes.

Safety rules from the design document:
  * colour must agree across several frames before it is spoken
  * say "appears red/green", and "unclear" when the colour cannot be read
  * never say it is safe to cross
"""
from __future__ import annotations

from collections import Counter, deque
from typing import Optional, Sequence

import numpy as np

from ..config import ModuleConfig
from ..types import TRAFFIC_LIGHT_ID, ModuleEvent, Priority


def classify_light(crop_bgr: np.ndarray) -> Optional[str]:
    """'red', 'amber', 'green' or None from a crop around one light."""
    import cv2

    if crop_bgr is None or crop_bgr.size == 0 or min(crop_bgr.shape[:2]) < 4:
        return None
    hsv = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2HSV)
    h = hsv[..., 0].astype(np.int32)
    s = hsv[..., 1].astype(np.int32)
    v = hsv[..., 2].astype(np.int32)
    lit = (v > 140) & (s > 80)
    counts = {
        "red": int(np.sum(lit & ((h <= 8) | (h >= 165)))),
        "amber": int(np.sum(lit & (h >= 12) & (h <= 32))),
        # Singapore pedestrian green looks blue-green on camera, so allow up to cyan.
        "green": int(np.sum(lit & (h >= 40) & (h <= 98))),
    }
    area = crop_bgr.shape[0] * crop_bgr.shape[1]
    ranked = sorted(counts.items(), key=lambda kv: kv[1], reverse=True)
    (best, n1), (_, n2) = ranked[0], ranked[1]
    if n1 < max(6, 0.02 * area):
        return None
    if n1 < 2 * n2:
        return None
    return best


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
            if (y2 - y1) >= 10 and area > best_area:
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
