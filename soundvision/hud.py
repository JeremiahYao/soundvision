"""Debug window for development on a laptop or a Pi with a screen.

Not used on the worn device (nothing is ever saved). Keys:
  w = "what's ahead"   b = battery estimate   m = quiet mode   q = quit
"""
from __future__ import annotations

from typing import List, Optional, Sequence

import numpy as np

from .geometry import GroundModel
from .types import Alert, Obstacle, Scene, SystemStatus

COLOURS = {"camera": (0, 200, 255), "depth": (255, 120, 0), "ultrasonic": (0, 255, 0),
           "radar": (200, 0, 200)}


def draw(frame: np.ndarray, ground: GroundModel, tracks: Sequence, scene: Optional[Scene],
         status: Optional[SystemStatus], recent: List[Alert], corridor_half: float,
         depth_ok: bool = False) -> np.ndarray:
    import cv2

    img = frame.copy()
    H, W = img.shape[:2]
    # walking corridor on the ground
    fwd = np.linspace(0.8, 6.0, 20)
    for side in (-corridor_half, corridor_half):
        u, v, ok = ground.project(fwd, np.full_like(fwd, side))
        pts = [(int(a), int(b)) for a, b, o in zip(u, v, ok) if o and np.isfinite(a) and np.isfinite(b)]
        for p, q in zip(pts, pts[1:]):
            cv2.line(img, p, q, (80, 255, 80), 1)
    hv = int(ground.horizon_v())
    cv2.line(img, (0, hv), (W, hv), (120, 120, 120), 1)

    by_track = {}
    if scene is not None:
        for o in scene.obstacles:
            if o.track_id is not None and o.source == "camera":
                by_track[o.track_id] = o
    for tr in tracks:
        x1, y1, x2, y2 = (int(v) for v in tr.det.box)
        o: Optional[Obstacle] = by_track.get(tr.id)
        colour = (0, 0, 255) if (o and o.in_corridor) else (0, 200, 255)
        cv2.rectangle(img, (x1, y1), (x2, y2), colour, 2)
        text = f"{tr.det.label} #{tr.id}"
        if o:
            text += f" {o.forward_m:.1f}m"
            if o.ttc_s < 10:
                text += f" ttc {o.ttc_s:.1f}s"
        cv2.putText(img, text, (x1, max(12, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, colour, 1)

    y = 18
    lines = []
    if status is not None:
        t = f"{status.temperature_c:.0f}C" if status.temperature_c else "-"
        lines.append(f"fps {status.fps:4.1f}  temp {t}  battery~{status.battery_pct or 0:.0f}%"
                     f"  depth {'on' if depth_ok else 'off'}")
    if scene is not None:
        lines.append(f"clear-confident {scene.clear_confident}  free {','.join(scene.free_sides) or '-'}")
        for o in scene.obstacles:
            if o.source != "camera":
                lines.append(f"{o.source}: {o.label} {o.forward_m:.2f}m {o.side}")
    for a in recent[-3:]:
        lines.append(f"> [{a.priority.name}] {a.text}")
    for line in lines:
        cv2.putText(img, line, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
        cv2.putText(img, line, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        y += 18
    return img
