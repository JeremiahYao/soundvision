"""Are the camera's distances right? Lines on the floor at 1-5 m.

    python tools/check_hardware.py distance

Wear the device, stand straight on flat floor, and put tape across the floor
at 1, 2, 3, 4 and 5 m in front of your toes (measured from the point under the
camera). The check reads the tilt sensor and mount.camera_height_m and saves
distance_check.jpg with lines where SoundVision thinks those distances are,
plus short ticks at +-10 %. If each piece of tape sits between its line's
ticks, the distance maths is right.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence

import numpy as np

from .geometry import GroundModel

DISTANCES = (1.0, 2.0, 3.0, 4.0, 5.0)
TOLERANCE = 0.10          # spoken distances are bands (< 1 m, < 2 m, further), so 10 % is plenty


@dataclass
class LineInfo:
    distance_m: float
    row: float            # picture row of the line at the centre
    row_near: float       # row of (1 - TOLERANCE) x distance
    row_far: float        # row of (1 + TOLERANCE) x distance
    visible: bool

    @property
    def tolerance_px(self) -> float:
        return min(abs(self.row_near - self.row), abs(self.row - self.row_far))


def _row(ground: GroundModel, d: float, lateral: float = 0.0) -> tuple:
    u, v, ok = ground.project([d], [lateral], [0.0])
    return float(u[0]), float(v[0]), bool(ok[0])


def line_table(ground: GroundModel, distances: Sequence[float] = DISTANCES) -> List[LineInfo]:
    H = ground.cam.height
    out = []
    for d in distances:
        _, v, ok = _row(ground, d)
        _, vn, _ = _row(ground, d * (1 - TOLERANCE))
        _, vf, _ = _row(ground, d * (1 + TOLERANCE))
        out.append(LineInfo(d, v, vn, vf, ok and 0 <= v < H))
    return out


def draw(frame: np.ndarray, ground: GroundModel, distances: Sequence[float] = DISTANCES,
         half_width_m: float = 1.0) -> np.ndarray:
    """The frame with a line across the floor at each distance (1 m either side
    of the walking line), ticks at +-10 % and the distance written beside it."""
    import cv2

    img = frame.copy()
    for info in line_table(ground, distances):
        if not info.visible:
            continue
        d = info.distance_m
        ls = np.linspace(-half_width_m, half_width_m, 21)
        u, v, ok = ground.project([d] * len(ls), list(ls), [0.0] * len(ls))
        pts = np.stack([u, v], axis=1)[np.asarray(ok)].round().astype(np.int32)
        if len(pts) >= 2:
            cv2.polylines(img, [pts], False, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.polylines(img, [pts], False, (0, 255, 255), 1, cv2.LINE_AA)
        for k in (1 - TOLERANCE, 1 + TOLERANCE):
            for side in (-half_width_m, half_width_m):
                uu, vv, okk = ground.project([d * k], [side], [0.0])
                if okk[0]:
                    cv2.line(img, (int(uu[0]) - 6, int(round(vv[0]))), (int(uu[0]) + 6, int(round(vv[0]))),
                             (0, 0, 255), 1)
        cu, cv_, _ = _row(ground, d, half_width_m)
        cv2.putText(img, f"{d:g} m", (min(int(cu) + 4, img.shape[1] - 40), int(cv_) - 3),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, f"{d:g} m", (min(int(cu) + 4, img.shape[1] - 40), int(cv_) - 3),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
    return img


def tilt_for_error(ground: GroundModel, d: float, frac: float = TOLERANCE) -> float:
    """Tilt error (deg) that makes a tape at d m look `frac` further away."""
    h = ground.h
    return math.degrees(math.atan2(h, d) - math.atan2(h, d * (1 + frac)))


def advice(ground: GroundModel, camera_height_m: float, pitch_deg: float) -> List[str]:
    rows = line_table(ground)
    out = [f"Camera height {camera_height_m:.2f} m (mount.camera_height_m), tilt {pitch_deg:.1f} deg "
           "(from the tilt sensor).",
           "Each line may be off its tape by up to (the red ticks are +-10 %):"]
    for r in rows:
        if r.visible:
            out.append(f"  {r.distance_m:g} m line: picture row {r.row:5.0f}, up to {r.tolerance_px:4.1f} px "
                       f"({r.distance_m * (1 - TOLERANCE):.2f}-{r.distance_m * (1 + TOLERANCE):.2f} m)")
        else:
            out.append(f"  {r.distance_m:g} m line: not in the picture")
    t5 = tilt_for_error(ground, 5.0)
    out += [
        "If a tape is outside its ticks:",
        "  * Every line too near or too far by about the same share (all tapes beyond their",
        "    lines, say): the height is wrong. Distances scale with it: set",
        "    camera_height_m = camera_height_m x (real tape distance / line distance),",
        f"    e.g. tape at 3 m under the 3.3 m line: {camera_height_m:.2f} x 3 / 3.3 = "
        f"{camera_height_m * 3 / 3.3:.2f} m. 10 % of the height is {0.1 * camera_height_m:.2f} m.",
        "  * The 1 m line fits but the far lines are off more and more: the tilt is wrong.",
        f"    A {t5:.1f} deg error already moves the 5 m line by 10 %. Stand straight and set",
        "    mount.imu_pitch_offset_deg (tools/check_hardware.py imu).",
        "  * Lines fit in the middle but not at the picture's sides, or are bent: run",
        "    tools/calibrate_camera.py with the printed chessboard.",
    ]
    return out
