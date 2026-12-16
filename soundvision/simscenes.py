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


# ---------------------------------------------------------------------------
# Traffic light crops

# Lamp colours as cameras record them (BGR), from real traffic light crops:
# red is pinkish, amber orange, and LED / Singapore pedestrian green cyan.
_LAMP_BGR = {"red": (70, 40, 255), "amber": (0, 165, 255), "green": (205, 235, 50)}


@dataclass
class LightCase:
    crop: np.ndarray
    truth: Optional[str]          # "red" / "amber" / "green", or None when no lamp is lit
    kind: str                     # "vehicle" (3 lamps) or "pedestrian" (red/green man)
    background: str               # what else the detector box includes
    size_px: int                  # height of the signal head in the camera image
    exposure: str                 # "white core", "saturated", "dim"
    housing: str                  # "dark" or "washed out"

    @property
    def label(self) -> str:
        return (f"{self.kind} {self.truth or 'off'} {self.size_px}px, {self.background} behind, "
                f"{self.exposure}, {self.housing} housing")

    @property
    def group(self) -> str:
        return self.background


def _person_mask(h: int, w: int, walking: bool) -> np.ndarray:
    """Rough standing (red) or walking (green) man figure."""
    import cv2

    m = np.zeros((h, w), np.uint8)
    cx = w // 2
    cv2.circle(m, (cx, int(0.14 * h)), max(1, int(0.10 * h)), 255, -1)
    cv2.line(m, (cx, int(0.25 * h)), (cx, int(0.60 * h)), 255, max(1, w // 5))
    if walking:
        cv2.line(m, (cx, int(0.60 * h)), (int(cx - 0.3 * w), int(0.95 * h)), 255, max(1, w // 7))
        cv2.line(m, (cx, int(0.60 * h)), (int(cx + 0.3 * w), int(0.95 * h)), 255, max(1, w // 7))
        cv2.line(m, (cx, int(0.32 * h)), (int(cx + 0.35 * w), int(0.50 * h)), 255, max(1, w // 8))
    else:
        cv2.line(m, (cx, int(0.60 * h)), (cx, int(0.95 * h)), 255, max(1, w // 5))
        cv2.line(m, (cx, int(0.32 * h)), (int(cx - 0.25 * w), int(0.55 * h)), 255, max(1, w // 8))
        cv2.line(m, (cx, int(0.32 * h)), (int(cx + 0.25 * w), int(0.55 * h)), 255, max(1, w // 8))
    return m


def _background(h: int, w: int, kind: str, rng: np.random.Generator) -> np.ndarray:
    import cv2

    img = np.zeros((h, w, 3), np.float32)
    if kind == "blue sky":
        top, bot = np.array([235, 180, 120]), np.array([250, 215, 175])
        t = np.linspace(0, 1, h)[:, None, None]
        img[:] = top * (1 - t) + bot * t
    elif kind == "white sky":
        img[:] = rng.uniform(215, 250)
    elif kind == "trees":
        img[:] = (40, 110, 60)
        for _ in range(int(h * w / 40) + 3):
            c = (rng.uniform(20, 90), rng.uniform(90, 200), rng.uniform(40, 120))
            cv2.circle(img, (int(rng.uniform(0, w)), int(rng.uniform(0, h))),
                       int(rng.uniform(2, max(3, w / 6))), c, -1)
    elif kind == "building":
        img[:] = (rng.uniform(150, 200), rng.uniform(170, 215), rng.uniform(190, 230))   # beige
        step = max(6, w // 4)
        for y in range(2, h, step):
            for x in range(2, w, step):
                cv2.rectangle(img, (x, y), (x + step // 2, y + step // 2), (90, 80, 70), -1)
    elif kind == "red signage":
        img[:] = (60, 60, 70)
        cv2.rectangle(img, (0, int(0.55 * h)), (int(0.35 * w), h), (40, 40, 220), -1)
    else:                                       # "none": tight box
        img[:] = (60, 60, 60)
    return img


def render_light(truth: Optional[str], kind: str, background: str, size_px: int, exposure: str,
                 housing: str, margin: float, rng: np.random.Generator) -> np.ndarray:
    """A detector crop around one signal head, as the camera would record it.

    Drawn large, then shrunk to `size_px` (the head's height in the image),
    so far-away lights lose detail like they do on a real sensor."""
    import cv2

    S = 8                                        # draw at 8x, then shrink
    hh = 120 if kind == "vehicle" else 90        # head height at the drawing scale (px)
    hw = 44 if kind == "vehicle" else 46
    mx, my = int(margin * hw), int(margin * hh)
    Hc, Wc = hh + 2 * my, hw + 2 * mx
    img = _background(Hc, Wc, background, rng)
    hcol = rng.uniform(25, 55) if housing == "dark" else rng.uniform(150, 195)
    cv2.rectangle(img, (mx, my), (mx + hw, my + hh), (hcol, hcol, hcol + 5), -1)
    lamps = ["red", "amber", "green"] if kind == "vehicle" else ["red", "green"]
    slot = hh / len(lamps)
    for i, name in enumerate(lamps):
        cy = int(my + slot * (i + 0.5))
        cx = mx + hw // 2
        rad = int(0.38 * min(slot, hw))
        lit = truth == name
        if not lit:
            dim = hcol * 0.7 + 10
            cv2.circle(img, (cx, cy), rad, (dim, dim, dim), -1)
            continue
        base = np.array(_LAMP_BGR[name], np.float32)
        if exposure == "dim":                      # daylight-dimmed LED: darker, fully coloured
            halo, core = base * 0.55, base * 0.6
        elif exposure == "saturated":
            halo, core = base, base
        else:                                      # "white core": over-exposed centre
            halo, core = base, base * 0.25 + 255 * 0.75
        if kind == "pedestrian":
            fig = _person_mask(int(1.6 * rad), int(1.1 * rad), walking=(name == "green"))
            y0, x0 = cy - fig.shape[0] // 2, cx - fig.shape[1] // 2
            layer = np.zeros(img.shape[:2], np.float32)
            layer[y0:y0 + fig.shape[0], x0:x0 + fig.shape[1]] = fig / 255.0
        else:
            layer = np.zeros(img.shape[:2], np.float32)
            cv2.circle(layer, (cx, cy), rad, 1.0, -1)
        glow = cv2.GaussianBlur(layer, (0, 0), 3.0)
        inner = cv2.erode(layer, np.ones((5, 5), np.uint8), iterations=2)
        a = np.clip(glow * 1.2, 0, 1)[..., None]
        img = img * (1 - a) + halo * a
        b = inner[..., None]
        img = img * (1 - b) + core * b
    # shrink to the size the camera sees, then sensor noise and a little blur
    scale = size_px / float(hh)
    out_w, out_h = max(3, int(round(Wc * scale))), max(4, int(round(Hc * scale)))
    small = cv2.resize(img, (out_w, out_h), interpolation=cv2.INTER_AREA)
    small += rng.normal(0, 4.0, small.shape).astype(np.float32)
    if min(out_w, out_h) >= 8 and rng.random() < 0.5:
        small = cv2.GaussianBlur(small, (3, 3), 0.7)
    return np.clip(small, 0, 255).astype(np.uint8)


def light_cases(n: int = 600, seed: int = 21) -> List[LightCase]:
    rng_py = random.Random(seed)
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n):
        kind = rng_py.choice(["vehicle", "pedestrian", "pedestrian"])
        choices = ["red", "green", None] + (["amber"] if kind == "vehicle" else [])
        truth = rng_py.choice(choices)
        bg = rng_py.choice(["none", "blue sky", "white sky", "trees", "building", "red signage"])
        size = rng_py.choice([8, 10, 12, 16, 24, 40, 64])
        exposure = rng_py.choice(["white core", "white core", "saturated", "dim"])
        housing = rng_py.choice(["dark", "dark", "washed out"])
        margin = 0.0 if bg == "none" else rng_py.uniform(0.1, 0.5)
        crop = render_light(truth, kind, bg, size, exposure, housing, margin, rng)
        out.append(LightCase(crop, truth, kind, bg, size, exposure, housing))
    return out
