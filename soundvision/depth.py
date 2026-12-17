"""Depth from the AI HAT+ with automatic scaling to metres.

The depth model (e.g. scdepthv3 from the Hailo Model Zoo) only gives
*relative* depth. Instead of the old two-point MiDaS calibration, every frame
we compare the model's output on the ground in front of the user with the
distance the ground must be at (known from camera height and tilt), and fit
metric = a * relative + b. If the fit is poor (e.g. a wall fills the view),
the last good scale is kept for a couple of seconds, then depth is marked
unreliable and the pipeline falls back to geometry and ultrasonic.
"""
from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

from .config import CorridorConfig, DepthConfig, MountConfig
from .geometry import GroundModel
from .timing import TIMER as T
from .types import Detection, Obstacle

log = logging.getLogger(__name__)


def postprocess(raw: np.ndarray, mode: str) -> np.ndarray:
    """Model output -> relative depth (bigger = further)."""
    raw = raw.astype(np.float32)
    if raw.ndim == 3:
        raw = raw[..., 0]
    if mode == "scdepthv3":
        # Hailo Model Zoo post-processing for SC-Depth v3.
        sig = 1.0 / (1.0 + np.exp(-raw))
        return 1.0 / (sig * 10.0 + 0.009)
    if mode == "inverse":
        return 1.0 / np.maximum(raw, 1e-6)
    return raw


def crop_padding(rel: np.ndarray, frame_hw: Tuple[int, int], input_hw: Tuple[int, int],
                 scale: float, pad: Tuple[int, int]) -> np.ndarray:
    """The part of a model output that shows the frame (not the letterbox padding)."""
    oh, ow = rel.shape[:2]
    fy, fx = oh / input_hw[0], ow / input_hw[1]
    x0, y0 = int(round(pad[0] * fx)), int(round(pad[1] * fy))
    x1 = min(ow, x0 + max(1, int(round(frame_hw[1] * scale * fx))))
    y1 = min(oh, y0 + max(1, int(round(frame_hw[0] * scale * fy))))
    return rel[y0:y1, x0:x1]


class HailoDepthModel:
    def __init__(self, cfg: DepthConfig):
        from .hailo_runtime import HailoModel

        self.cfg = cfg
        self.model = HailoModel(cfg.hef_path)
        self.out_name = self.model.output_names[0]

    def relative_depth(self, frame_bgr: np.ndarray) -> np.ndarray:
        import cv2

        from .detector import letterbox

        in_h, in_w, _ = self.model.input_shape
        with T.sub("prep"):                       # timing: Python (OpenCV)
            rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
            # Keep the picture's shape: squeezing a portrait frame into the model's
            # landscape input would bend every surface. Pad it instead, then cut the
            # padding off the output so the map covers exactly the frame.
            img, scale, (px, py) = letterbox(rgb, (in_h, in_w))
        with T.sub("chip"):                       # timing: the AI chip (and the PCIe copy)
            out = self.model.infer(img)[self.out_name]
        with T.sub("post"):                       # timing: Python (numpy)
            out = np.asarray(out)
            if out.ndim == 4:
                out = out[0]
            rel = postprocess(out, self.cfg.postprocess)
            return crop_padding(rel, frame_bgr.shape[:2], (in_h, in_w), scale, (px, py))

    def close(self) -> None:
        self.model.close()


@dataclass
class DepthResult:
    valid: bool
    metric: Optional[np.ndarray] = None     # metres along the optical axis, model resolution
    scale: float = 0.0
    offset: float = 0.0
    r2: float = 0.0
    corridor: Optional[Obstacle] = None
    left_blocked: bool = False
    right_blocked: bool = False
    corridor_clear_to_m: float = 0.0        # nearest corridor point (or max range)
    # How far the narrower body-width corridor (corridor.stop_half_width_m) is
    # clear, and the 3D points the scan used (forward, lateral, height).
    body_clear_to_m: float = 0.0
    points: Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]] = None


def robust_line_fit(x: np.ndarray, y: np.ndarray) -> Tuple[float, float, float]:
    """Fit y = a*x + b, drop outliers once, return (a, b, r2)."""
    def fit(xx, yy):
        A = np.stack([xx, np.ones_like(xx)], axis=1)
        sol, *_ = np.linalg.lstsq(A, yy, rcond=None)
        return float(sol[0]), float(sol[1])

    a, b = fit(x, y)
    res = y - (a * x + b)
    mad = np.median(np.abs(res - np.median(res))) + 1e-6
    keep = np.abs(res) < 3.0 * 1.4826 * mad
    if keep.sum() >= 10:
        x, y = x[keep], y[keep]
        a, b = fit(x, y)
    pred = a * x + b
    ss_res = float(np.sum((y - pred) ** 2))
    ss_tot = float(np.sum((y - np.mean(y)) ** 2)) + 1e-9
    return a, b, 1.0 - ss_res / ss_tot


class DepthScaler:
    """Fits relative depth to metres using the ground in front of the user."""

    def __init__(self, cfg: DepthConfig, hold_s: float = 2.0):
        self.cfg = cfg
        self.hold_s = hold_s
        self.a: Optional[float] = None
        self.b = 0.0
        self.r2 = 0.0
        self.last_good = -1e9

    def update(self, rel: np.ndarray, ground: GroundModel, frame_size: Tuple[int, int],
               exclude: Sequence[Detection], now: float) -> bool:
        H, W = frame_size
        mh, mw = rel.shape
        sx, sy = W / mw, H / mh
        horizon = ground.horizon_v()
        top = max(horizon + 0.3 * (H - horizon), H * 0.45)
        rows = np.linspace(top, H - 4, 14)
        cols = np.linspace(W * 0.2, W * 0.8, 16)
        uu, vv = np.meshgrid(cols, rows)
        uu, vv = uu.ravel(), vv.ravel()
        keep = np.ones_like(uu, dtype=bool)
        for d in exclude:
            x1, y1, x2, y2 = d.box
            keep &= ~((uu >= x1) & (uu <= x2) & (vv >= y1) & (vv <= y2))
        uu, vv = uu[keep], vv[keep]
        if uu.size < 40:
            return self.valid(now)
        # snap to model pixels and use each pixel's centre in frame coordinates
        mu = np.clip((uu / sx).astype(int), 0, mw - 1)
        mv = np.clip((vv / sy).astype(int), 0, mh - 1)
        z_ground = ground.ground_depth((mu + 0.5) * sx, (mv + 0.5) * sy)
        ok = np.isfinite(z_ground) & (z_ground > 0.5) & (z_ground < 10.0)
        if ok.sum() < 40:
            return self.valid(now)
        x = rel[mv[ok], mu[ok]].astype(np.float64)
        y = z_ground[ok]
        if np.std(x) < 1e-6:
            return self.valid(now)
        a, b, r2 = robust_line_fit(x, y)
        if a > 0 and r2 >= self.cfg.min_fit_r2:
            if self.a is None or now - self.last_good > self.hold_s:
                self.a, self.b = a, b
            else:
                k = 0.3
                self.a += k * (a - self.a)
                self.b += k * (b - self.b)
            self.r2 = r2
            self.last_good = now
        return self.valid(now)

    def valid(self, now: float) -> bool:
        return self.a is not None and now - self.last_good <= self.hold_s

    def to_metric(self, rel: np.ndarray) -> np.ndarray:
        return np.maximum(self.a * rel + self.b, 0.05)


def depth_points(metric: np.ndarray, ground: GroundModel, frame_size: Tuple[int, int],
                 cfg: DepthConfig) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(forward, lateral, height) of a grid of depth-map points."""
    H, W = frame_size
    mh, mw = metric.shape
    mcols = np.unique(np.linspace(0, mw - 1, min(cfg.grid_cols, mw)).astype(int))
    mrows = np.unique(np.linspace(0, mh - 1, min(cfg.grid_rows, mh)).astype(int))
    mu, mv = np.meshgrid(mcols, mrows)
    mu, mv = mu.ravel(), mv.ravel()
    uu, vv = (mu + 0.5) * W / mw, (mv + 0.5) * H / mh
    return ground.point_from_depth(uu, vv, metric[mv, mu])


def body_clear_to(points, cfg: DepthConfig, corridor: CorridorConfig, mount: MountConfig) -> float:
    """How far the body-width corridor (stop_half_width_m) is clear."""
    fwd, lat, hgt = points
    top = mount.user_height_m + corridor.head_margin_m
    core = ((hgt > corridor.min_height_m) & (hgt < top) & (fwd > 0.3) & (fwd < corridor.max_range_m)
            & (np.abs(lat) < corridor.stop_half_width_m))
    if int(core.sum()) < cfg.min_points:
        return corridor.max_range_m
    return float(np.sort(fwd[core])[cfg.min_points - 1])


def scan_corridor(metric: np.ndarray, ground: GroundModel, frame_size: Tuple[int, int],
                  cfg: DepthConfig, corridor: CorridorConfig, mount: MountConfig, points=None
                  ) -> Tuple[Optional[Obstacle], bool, bool, float]:
    """Look for anything inside the walking corridor, whatever it is.

    Returns (nearest corridor obstacle or None, left blocked, right blocked,
    distance the corridor is clear to).
    """
    fwd, lat, hgt = points if points is not None else depth_points(metric, ground, frame_size, cfg)
    top = mount.user_height_m + corridor.head_margin_m
    in_height = (hgt > corridor.min_height_m) & (hgt < top)
    in_range = (fwd > 0.3) & (fwd < corridor.max_range_m)
    hw = corridor.half_width_m
    core = in_height & in_range & (np.abs(lat) < hw)
    near_side = in_height & (fwd > 0.3) & (fwd < 2.5)
    left = near_side & (lat <= -hw) & (lat > -(hw + corridor.side_width_m))
    right = near_side & (lat >= hw) & (lat < hw + corridor.side_width_m)
    left_blocked = int(left.sum()) >= cfg.min_points
    right_blocked = int(right.sum()) >= cfg.min_points

    n = int(core.sum())
    if n < cfg.min_points:
        return None, left_blocked, right_blocked, corridor.max_range_m
    f_core, l_core, h_core = fwd[core], lat[core], hgt[core]
    order = np.argsort(f_core)
    # distance = the k-th nearest point, so a few noisy points do not trigger alerts
    k = cfg.min_points - 1
    dist = float(f_core[order[k]])
    near = f_core <= dist + 0.5
    h_min, h_max = float(np.min(h_core[near])), float(np.max(h_core[near]))
    if h_min > 1.0:
        band = "head"
    elif h_max < 0.6:
        band = "low"
    else:
        band = "body"
    obs = Obstacle(source="depth", label="obstacle", forward_m=dist,
                   lateral_m=float(np.median(l_core[near])), in_corridor=True,
                   height_band=band, clearance_m=float(np.percentile(np.abs(l_core[near]), 10)))
    return obs, left_blocked, right_blocked, dist


class DepthPipeline:
    """Runs the depth model every few frames and keeps the latest result."""

    def __init__(self, cfg: DepthConfig, corridor: CorridorConfig, mount: MountConfig,
                 model=None):
        self.cfg = cfg
        self.corridor = corridor
        self.mount = mount
        self.model = model
        self.scaler = DepthScaler(cfg)
        self._frame_no = 0
        self.last = DepthResult(valid=False)

    def process(self, frame_bgr: np.ndarray, ground: GroundModel,
                detections: Sequence[Detection], now: float,
                rel: Optional[np.ndarray] = None) -> DepthResult:
        self._frame_no += 1
        if rel is None:
            if self.model is None:
                return DepthResult(valid=False)
            if (self._frame_no - 1) % max(1, self.cfg.every_n_frames) != 0 and self.last.metric is not None:
                if not self.scaler.valid(now):
                    self.last = DepthResult(valid=False)
                return self.last
            rel = self.model.relative_depth(frame_bgr)
        with T.sub("post"):                       # timing: Python (numpy)
            return self._metric(frame_bgr, ground, detections, now, rel)

    def _metric(self, frame_bgr: np.ndarray, ground: GroundModel,
                detections: Sequence[Detection], now: float, rel: np.ndarray) -> DepthResult:
        H, W = frame_bgr.shape[:2]
        if not self.scaler.update(rel, ground, (H, W), detections, now):
            self.last = DepthResult(valid=False, r2=self.scaler.r2)
            return self.last
        metric = self.scaler.to_metric(rel)
        pts = depth_points(metric, ground, (H, W), self.cfg)
        obs, lb, rb, clear_to = scan_corridor(metric, ground, (H, W), self.cfg,
                                              self.corridor, self.mount, points=pts)
        self.last = DepthResult(valid=True, metric=metric, scale=self.scaler.a,
                                offset=self.scaler.b, r2=self.scaler.r2, corridor=obs,
                                left_blocked=lb, right_blocked=rb, corridor_clear_to_m=clear_to,
                                body_clear_to_m=body_clear_to(pts, self.cfg, self.corridor, self.mount),
                                points=pts)
        return self.last

    def box_distance(self, result: DepthResult, det: Detection, frame_size: Tuple[int, int],
                     ground: GroundModel) -> Optional[Tuple[float, float]]:
        """(forward, lateral) of a detection from the depth map, or None."""
        if not result.valid or result.metric is None:
            return None
        H, W = frame_size
        mh, mw = result.metric.shape
        x1, y1, x2, y2 = det.box
        bw, bh = x2 - x1, y2 - y1
        cx1, cx2 = x1 + 0.2 * bw, x2 - 0.2 * bw
        cy1, cy2 = y1 + 0.2 * bh, y2 - 0.2 * bh
        u1, u2 = int(cx1 * mw / W), max(int(cx2 * mw / W), int(cx1 * mw / W) + 1)
        v1, v2 = int(cy1 * mh / H), max(int(cy2 * mh / H), int(cy1 * mh / H) + 1)
        patch = result.metric[max(0, v1):min(mh, v2), max(0, u1):min(mw, u2)]
        if patch.size == 0:
            return None
        z = float(np.percentile(patch, 25))
        cu, cv = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        fwd, lat, _ = ground.point_from_depth(cu, cv, z)
        return float(fwd), float(lat)

    def close(self) -> None:
        if self.model is not None:
            self.model.close()
