"""Harder, more realistic test scenes for the steps and traffic light modules.

The main simulator (sim.py) draws perfect stairs and perfect traffic lights, so
the modules pass there easily. These scenes add what goes wrong outside:

Stairs: low contrast between tread and riser, narrow flights, stairs met at an
angle, different riser/tread sizes, nosing strips, uneven light, camera noise,
chest bounce and a small tilt-sensor error. Flat look-alikes that must NOT be
called steps: paving lines at many spacings, tactile dots, railing shadows,
kerbs and drain grates.

Traffic lights: LED lamps that saturate to a white core with a coloured halo,
dim lamps in bright daylight, small far-away lights, red/green man shapes,
flashing green, loose detector boxes that include sky, trees or buildings, and
vehicle lights (three lamps, amber possible).

Used by tools/bench_modules.py (full numbers) and tests/test_hard_cases.py.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field, replace
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .config import Config, load_config
from .geometry import CameraModel, GroundModel
from .types import Pose

# ---------------------------------------------------------------------------
# Ground scenes (stairs and flat look-alikes)


@dataclass
class GroundScene:
    kind: str                      # "stairs", "lines", "dots", "rail_shadow", "kerb", "grate"
    start: float = 4.0             # forward distance (m) of the first edge at t=0, walking axis
    yaw_deg: float = 0.0           # how far the pattern is turned from square-on
    lateral: float = 0.0           # sideways offset of the pattern's centre
    width: float = 2.0             # stairs: width of the flight
    riser: float = 0.15
    tread: float = 0.30
    n: int = 8
    contrast: float = 40.0         # grey-level difference (tread vs riser, or line vs ground)
    nosing: bool = False           # contrasting strip along each step edge
    spacing: float = 0.30          # lines: distance between lines
    line_w: float = 0.02
    base: float = 120.0            # ground / tread grey level
    pitch_err_deg: float = 0.0     # tilt sensor error (estimated minus true)
    height_err_m: float = 0.0      # set camera height minus true camera height
    noise: float = 7.0             # camera noise (grey levels, std dev)
    light_grad: float = 25.0       # slow brightness change across the frame
    blur: int = 0                  # vertical motion blur (pixels)
    seed: int = 0

    def label(self) -> str:
        if self.kind == "stairs":
            return (f"stairs c={self.contrast:.0f} yaw={self.yaw_deg:.0f} w={self.width:.1f} "
                    f"r/t={self.riser:.3f}/{self.tread:.2f} pitch_err={self.pitch_err_deg:+.1f}"
                    f"{' nosing' if self.nosing else ''}")
        if self.kind == "lines":
            return (f"lines every {self.spacing:.2f} m c={self.contrast:.0f} yaw={self.yaw_deg:.0f} "
                    f"pitch_err={self.pitch_err_deg:+.1f}")
        return f"{self.kind} c={self.contrast:.0f} pitch_err={self.pitch_err_deg:+.1f}"


def _rot(f, l, cx, yaw):
    """Turn points (f, l) about (cx, 0) by yaw (radians)."""
    c, s = math.cos(yaw), math.sin(yaw)
    df = np.asarray(f) - cx
    l = np.asarray(l)
    return cx + df * c - l * s, df * s + l * c


class GroundRenderer:
    """Draws a GroundScene into a camera frame for a given true pose."""

    def __init__(self, cam: CameraModel, true_h: float):
        self.cam = cam
        self.g = GroundModel(cam, true_h)

    def _poly(self, img, f, l, z, grey) -> None:
        import cv2

        u, v, ok = self.g.project(f, l, z)
        if not np.all(ok) or not np.all(np.isfinite(u)) or not np.all(np.isfinite(v)):
            return
        pts = np.round(np.stack([u, v], axis=1) * 16).astype(np.int32)
        cv2.fillConvexPoly(img, pts, float(grey), lineType=cv2.LINE_AA, shift=4)

    def _quad_ground(self, img, sc: GroundScene, travelled: float, f0, f1, l0, l1, grey, z=0.0):
        cx = sc.start - travelled
        f = [cx + f0, cx + f0, cx + f1, cx + f1]
        l = [sc.lateral + l0, sc.lateral + l1, sc.lateral + l1, sc.lateral + l0]
        f, l = _rot(f, np.asarray(l) - sc.lateral, cx, math.radians(sc.yaw_deg))
        l = l + sc.lateral
        if np.min(f) < 0.35:
            return
        self._poly(img, f, l, [z] * 4, grey)

    def render(self, sc: GroundScene, pose: Pose, travelled: float, rng: np.random.Generator):
        import cv2

        self.g.set_pose(pose)
        W, H = self.cam.width, self.cam.height
        img = np.full((H, W), sc.base, np.float32)
        hv = int(np.clip(self.g.horizon_v(), 0, H))
        img[:hv] = min(235.0, sc.base + 70)
        if sc.kind == "stairs":
            self._stairs(img, sc, travelled)
        elif sc.kind == "lines":
            k0 = 0
            for k in range(k0, 40):
                d = k * sc.spacing
                self._quad_ground(img, sc, travelled, d, d + sc.line_w, -1.6, 1.6, sc.base - sc.contrast)
        elif sc.kind == "dots":            # tactile warning paving
            for i in range(12):
                for j in range(-8, 9):
                    d, l = i * 0.06, j * 0.06
                    self._quad_ground(img, sc, travelled, d, d + 0.03, l - 0.015, l + 0.015,
                                      sc.base - sc.contrast)
        elif sc.kind == "rail_shadow":     # handrail balusters cast diagonal stripes
            sc2 = replace(sc, yaw_deg=sc.yaw_deg or 45.0)
            for k in range(25):
                d = k * 0.12
                self._quad_ground(img, sc2, travelled, d, d + 0.03, -2.5, 2.5, sc.base - sc.contrast)
        elif sc.kind == "kerb":            # one strong edge, then darker road
            self._quad_ground(img, sc, travelled, 0.0, 6.0, -3.0, 3.0, sc.base - sc.contrast)
        elif sc.kind == "grate":           # drain cover: dense bars across a 0.4 m strip
            for k in range(14):
                d = k * 0.03
                self._quad_ground(img, sc, travelled, d, d + 0.015, -0.6, 0.6, sc.base - sc.contrast)
        # uneven light, camera noise, motion blur
        yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
        img += sc.light_grad * (0.6 * xx / W + 0.4 * yy / H - 0.5)
        img += rng.normal(0.0, sc.noise, img.shape).astype(np.float32)
        if sc.blur > 1:
            img = cv2.blur(img, (1, sc.blur))
        out = np.clip(img, 0, 255).astype(np.uint8)
        return cv2.cvtColor(out, cv2.COLOR_GRAY2BGR)

    def _stairs(self, img, sc: GroundScene, travelled: float) -> None:
        """Rising stairs: each step has a riser (vertical, darker) and a tread (lit from above)."""
        half = sc.width / 2
        quads = []
        for k in range(sc.n):
            f = k * sc.tread
            z0, z1 = k * sc.riser, (k + 1) * sc.riser
            riser = [(f, -half, z0), (f, half, z0), (f, half, z1), (f, -half, z1)]
            tread = [(f, -half, z1), (f, half, z1), (f + sc.tread, half, z1), (f + sc.tread, -half, z1)]
            quads.append((f + 0.001, riser, sc.base - sc.contrast))
            quads.append((f + sc.tread / 2, tread, sc.base + 0.15 * sc.contrast * (k % 2)))
            if sc.nosing:
                strip = [(f, -half, z1), (f, half, z1), (f + 0.05, half, z1), (f + 0.05, -half, z1)]
                quads.append((f + 0.002, strip, sc.base + 60))
        cx = sc.start - travelled
        yaw = math.radians(sc.yaw_deg)
        for _, q, grey in sorted(quads, key=lambda t: -t[0]):        # far to near
            f, l, z = (np.asarray(a, dtype=np.float64) for a in zip(*q))
            f, l = _rot(cx + f, l, cx, yaw)
            l = l + sc.lateral
            if np.min(f) < 0.35:
                continue
            self._poly(img, f, l, z, grey)


def approach(sc: GroundScene, cfg: Optional[Config] = None, stop_at: float = 0.5,
             speed: float = 1.2, check_hz: float = 5.0, true_h: float = 1.30,
             bounce_deg: float = 1.5, imu_noise_deg: float = 0.3, nominal_pitch: float = 10.0):
    """Walk toward the scene and run the real GroundPatternModule.

    Returns (first distance at which "steps" was announced, or None,
             list of every distance at which it was announced).
    """
    from .modules.ground_patterns import GroundPatternModule

    cfg = cfg or load_config(None)
    cfg.modules.ground_check_every = 1
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    rend = GroundRenderer(cam, true_h)
    est = GroundModel(cam, true_h + sc.height_err_m)
    mod = GroundPatternModule(cfg.modules, cfg.corridor)
    rng = np.random.default_rng(sc.seed)
    prng = random.Random(sc.seed)
    phase = prng.uniform(0, 2 * math.pi)
    dt = 1.0 / check_hz
    t, travelled = 0.0, 0.0
    hits: List[float] = []
    while sc.start - travelled > stop_at:
        bounce = math.radians(bounce_deg) * math.sin(2 * math.pi * 1.8 * t + phase)
        true_p = math.radians(nominal_pitch) + bounce
        rend_img = rend.render(sc, Pose(true_p, 0.0, True, t), travelled, rng)
        est_p = true_p + math.radians(sc.pitch_err_deg) + math.radians(imu_noise_deg) * prng.gauss(0, 1)
        est.set_pose(Pose(est_p, 0.0, True, t))
        for ev in mod.update(rend_img, est, [], t):
            if ev.key == "steps":
                hits.append(sc.start - travelled)
        t += dt
        travelled += speed * dt
    return (hits[0] if hits else None), hits


def stair_cases(n: int = 120, seed: int = 7) -> List[GroundScene]:
    """Random but repeatable mix of realistic staircases."""
    rng = random.Random(seed)
    out = []
    sizes = [(0.15, 0.30), (0.175, 0.26), (0.12, 0.35), (0.16, 0.28), (0.14, 0.32)]
    for i in range(n):
        r, d = rng.choice(sizes)
        out.append(GroundScene(
            kind="stairs", start=5.0,
            contrast=rng.choice([60, 35, 20, 12]),
            yaw_deg=rng.choice([0, 0, 10, 20, 30]) * rng.choice([-1, 1]),
            width=rng.choice([2.0, 1.4, 1.0]),
            lateral=rng.uniform(-0.25, 0.25),
            riser=r, tread=d,
            nosing=rng.random() < 0.3,
            base=rng.uniform(90, 170),
            pitch_err_deg=rng.choice([0.0, 0.0, 2.0, -2.0]),
            height_err_m=rng.choice([0.0, 0.05, -0.05]),
            noise=rng.uniform(4, 10),
            light_grad=rng.uniform(0, 40),
            blur=rng.choice([0, 0, 3, 5]),
            seed=1000 + i))
    return out


def flat_cases(n: int = 120, seed: int = 11) -> List[GroundScene]:
    """Flat patterns that must never be called steps."""
    rng = random.Random(seed)
    out = []
    kinds = ["lines"] * 6 + ["dots", "rail_shadow", "kerb", "grate"]
    for i in range(n):
        kind = rng.choice(kinds)
        out.append(GroundScene(
            kind=kind, start=rng.uniform(1.5, 4.5),
            spacing=rng.choice([0.2, 0.25, 0.3, 0.4, 0.45, 0.6, 0.8, 1.0]),
            line_w=rng.choice([0.01, 0.02, 0.04]),
            contrast=rng.choice([60, 35, 20]),
            yaw_deg=rng.choice([0, 0, 10, 20]) * rng.choice([-1, 1]),
            base=rng.uniform(90, 170),
            pitch_err_deg=rng.choice([0.0, 0.0, 2.0, -2.0]),
            height_err_m=rng.choice([0.0, 0.05, -0.05]),
            noise=rng.uniform(4, 10),
            light_grad=rng.uniform(0, 40),
            blur=rng.choice([0, 0, 3]),
            seed=5000 + i))
    return out
