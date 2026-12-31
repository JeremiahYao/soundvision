"""Simulator: scripted scenes for testing the whole pipeline without hardware.

The world is drawn from the camera's point of view with the same geometry
the pipeline uses, the "detector" reports the boxes of the drawn objects, and
the ultrasonic sensor and rear radar get readings from the same world. Time
is virtual, so a 10-second scenario runs in well under a second.

Run one:  python -m soundvision --sim approach_person
List all: python -m soundvision --sim list
"""
from __future__ import annotations

import dataclasses
import math
import random
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from .config import Config
from .geometry import CameraModel, GroundModel
from .sensors.radar import RadarTarget
from .types import Detection, Pose


@dataclass
class SimSpecs:
    """How the simulated hardware behaves, taken from the parts' datasheets
    and from config.yaml (so changing a setting changes the simulation)."""
    process_fps: float = 15.0          # frames the Pi pipeline handles per second
    detect_latency_frames: int = 1     # detections arrive one processed frame late
    # Detector (YOLO on the AI HAT+): small/far objects are missed more often.
    min_box_px: float = 12.0
    p_detect_small: float = 0.3
    p_detect_medium: float = 0.8
    p_detect_large: float = 0.97
    box_jitter_px: float = 2.0         # each box edge moves by up to +- this many px a frame
    # A messy camera (`--camera messy`, MESSY_CAMERA): the real Pi's boxes jump in
    # size, flicker and merge. All off for the clean camera. tools/box_noise.py
    # measures them from a real recording (time_pipeline.py --save-boxes).
    box_top_jump_p: float = 0.0        # share of frames in which the box top jumps ...
    box_top_jump_lo: float = 1.0       # ... so that the height becomes lo ...
    box_top_jump_hi: float = 1.0       # ... to hi times the real height
    box_bottom_jump_p: float = 0.0     # share of frames in which the bottom edge moves ...
    box_bottom_jump_max: float = 0.0   # ... by up to this share of the height, up or down
    box_extra_miss_p: float = 0.0      # share of frames missed on top of the misses above
    box_merge_p: float = 0.0           # share of frames in which two close boxes come as one
    # A02YYUW: 3-450 cm, about 10 readings/s, accuracy +-(1 cm + 0.3%).
    ultra_period_s: float = 0.1
    ultra_max_m: float = 4.5
    ultra_bob_m: float = 0.02          # the chest moves up and down about 2 cm while walking
    # Some ultrasonic sensors send nothing at all when no echo comes back
    # (soft ground, nothing in range) instead of the ground echo.
    ultra_silent_without_echo: bool = False
    # HLK-LD2450: about 10 frames/s, +-60 deg wide, about 0.15 m accuracy.
    radar_period_s: float = 0.1
    radar_half_fov_deg: float = 60.0
    radar_half_vfov_deg: float = 35.0    # LD2450 datasheet: pitch +-35 deg
    # The user's arms swing behind the back while walking (seen by the rear radar).
    arm_swing_hz: float = 0.9
    arm_reach_m: float = 0.37
    radar_range_m: float = 6.0
    radar_noise_m: float = 0.07
    # MPU-6050 after the filter.
    imu_noise_deg: float = 0.3

    @classmethod
    def from_config(cls, cfg: Config, camera: str = "clean") -> "SimSpecs":
        sp = cls(ultra_max_m=cfg.ultrasonic.max_m, radar_range_m=cfg.radar.max_range_m)
        return sp.with_camera(camera)

    def with_camera(self, camera: str) -> "SimSpecs":
        """The same specs with the clean or the messy camera."""
        if camera not in CAMERAS:
            raise ValueError(f"unknown camera {camera!r}: {', '.join(CAMERAS)}")
        return dataclasses.replace(self, **CAMERAS[camera])

    @property
    def messy(self) -> bool:
        return any(getattr(self, k) != v for k, v in CAMERAS["clean"].items())

    def describe(self, cfg: Config, cam: CameraModel) -> List[str]:
        return [
            f"Camera: {cam.width}x{cam.height}, {cfg.camera.diag_fov_deg:.0f} deg lens "
            f"({math.degrees(cam.hfov_rad):.0f} x {math.degrees(cam.vfov_rad):.0f} deg), "
            f"{cfg.mount.camera_height_m:.2f} m high, tilted {cfg.mount.nominal_pitch_deg:.0f} deg down",
            f"Processing: {self.process_fps:.0f} frames/s, detections {self.detect_latency_frames} frame late, "
            f"small objects missed more often",
            *([f"Messy camera: boxes wobble +-{self.box_jitter_px:g} px; the top jumps in "
               f"{self.box_top_jump_p:.0%} of frames ({self.box_top_jump_lo:g}-{self.box_top_jump_hi:g} x "
               f"the height), the bottom moves in {self.box_bottom_jump_p:.0%} (up to "
               f"{self.box_bottom_jump_max:.0%}); {self.box_extra_miss_p:.0%} more missed; close boxes "
               f"merge in {self.box_merge_p:.0%}"] if self.messy else []),
            f"Ultrasonic A02YYUW: {cfg.ultrasonic.min_m:.2f}-{self.ultra_max_m:.1f} m, "
            f"{1 / self.ultra_period_s:.0f} readings/s, beam +-{cfg.ultrasonic.half_beam_deg:.0f} deg, ground echoes",
            f"Rear radar HLK-LD2450: {self.radar_range_m:.0f} m, +-{self.radar_half_fov_deg:.0f} deg, "
            f"{1 / self.radar_period_s:.0f} frames/s, +-{self.radar_noise_m * 100:.0f} cm noise",
            f"Tilt sensor MPU-6050: chest bounce while walking, +-{self.imu_noise_deg:.1f} deg noise",
        ]


# The camera's box settings. Clean: the simulator as it always was. Messy: the
# first guesses at the real Pi's boxes (a quick test reproduced the Pi's crash
# with them), to be replaced by what tools/box_noise.py measures on the Pi.
CAMERAS = {
    "clean": dict(box_jitter_px=2.0, box_top_jump_p=0.0, box_top_jump_lo=1.0, box_top_jump_hi=1.0,
                  box_bottom_jump_p=0.0, box_bottom_jump_max=0.0, box_extra_miss_p=0.0,
                  box_merge_p=0.0),
    "messy": dict(box_jitter_px=6.0, box_top_jump_p=0.15, box_top_jump_lo=0.3, box_top_jump_hi=1.3,
                  box_bottom_jump_p=0.05, box_bottom_jump_max=0.25, box_extra_miss_p=0.10,
                  box_merge_p=0.05),
}
MESSY_CAMERA = CAMERAS["messy"]


def _close_boxes(a, b) -> bool:
    """Overlapping, or closer than half a box width: could come as one box
    (the same test as tools/box_noise.py)."""
    aw, ah, bw, bh = a[2] - a[0], a[3] - a[1], b[2] - b[0], b[3] - b[1]
    gap = max(a[0], b[0]) - min(a[2], b[2])
    vgap = max(a[1], b[1]) - min(a[3], b[3])
    return gap < 0.5 * min(aw, bw) and vgap < 0.5 * min(ah, bh)


@dataclass
class SimObject:
    class_id: Optional[int]          # None = not something the detector knows (pole, glass)
    forward: float
    lateral: float
    v_forward: float = 0.0           # own velocity, + = moving away from the user
    v_lateral: float = 0.0
    width: float = 0.5
    height: float = 1.7
    bottom: float = 0.0              # > 0 for overhanging things (branches, signboards)
    colour: Tuple[int, int, int] = (60, 60, 160)
    visible: bool = True             # False = glass: camera sees nothing
    light: Optional[str] = None      # traffic light colour: "red"/"green"
    appear_at: float = 0.0
    vanish_at: float = 1e9
    # Changes of own speed: (from time, v_forward, v_lateral), in time order.
    # The world moves it exactly along them, also between frames (a person
    # stepping out of a doorway and stopping in the path).
    moves: List[Tuple[float, float, float]] = field(default_factory=list)

    def own_move(self, t0: float, t1: float) -> Tuple[float, float]:
        """How far it moves by its own speed from t0 to t1 (forward, lateral)."""
        if not self.moves:
            return self.v_forward * (t1 - t0), self.v_lateral * (t1 - t0)
        lo, hi = min(t0, t1), max(t0, t1)
        df = dl = 0.0
        vf, vl = self._start_v
        start = -1e9
        for t_change, nvf, nvl in self.moves + [(1e9, 0.0, 0.0)]:
            a, b = max(lo, start), min(hi, t_change)
            if b > a:
                df += vf * (b - a)
                dl += vl * (b - a)
            start, vf, vl = t_change, nvf, nvl
        sign = 1.0 if t1 >= t0 else -1.0
        return sign * df, sign * dl

    def speed_at(self, t: float) -> Tuple[float, float]:
        vf, vl = self._start_v
        for t_change, nvf, nvl in self.moves:
            if t >= t_change:
                vf, vl = nvf, nvl
        return vf, vl

    def __post_init__(self):
        self._start_v = (self.v_forward, self.v_lateral)


@dataclass
class RearObject:
    distance: float
    lateral: float
    closing: float                   # m/s toward the user
    appear_at: float = 0.0
    bottom: float = 0.0              # lowest and highest point above the ground (m)
    height: float = 1.7


@dataclass
class Scenario:
    name: str
    description: str
    duration: float
    user_speed: float = 1.2
    objects: List[SimObject] = field(default_factory=list)
    rear: List[RearObject] = field(default_factory=list)
    zebra_at: Optional[float] = None         # forward distance of the first stripe at t=0
    steps_at: Optional[float] = None
    tiles_at: Optional[float] = None         # flat lines every 0.3 m (paving), must NOT be "steps"
    # Long bright lines on the floor along the path (tactile paving strip
    # edges, kerbs), at these distances left (-) or right (+) of the walking line.
    path_lines: List[float] = field(default_factory=list)
    dark: bool = False
    # Colour (BGR) of what is seen above the horizon: sky by default; a dark
    # arcade or shop front for things in deep shadow.
    sky: Optional[Tuple[int, int, int]] = None
    pitch_deg: float = 16.0                  # camera tilt (the casing: 16 deg)
    bounce_deg: float = 1.5                  # chest bounce while walking
    events: List[Tuple[float, Callable[["SimWorld"], None]]] = field(default_factory=list)
    expect: List[str] = field(default_factory=list)       # phrases that must be heard
    expect_depth: List[str] = field(default_factory=list) # extra phrases in depth mode only
    forbid: List[str] = field(default_factory=list)       # phrases that must not be heard
    # The first "stop" must come no later than the device's own rule allows
    # (alerts.urgent_ttc_s / urgent_distance_m, see SimSession.stop_deadline).
    stop_in_time: bool = False
    # When the thing that must get "stop" steps into the walking path, for
    # something that appears suddenly (None: it is there from the start). If
    # that is already inside the rule's "stop" distance, "in time" means as
    # soon as the pipeline can first measure a closing speed (stop_deadline).
    steps_in_at: Optional[float] = None


class SimWorld:
    def __init__(self, scenario: Scenario, cfg: Config, camera: CameraModel, seed: int = 1,
                 specs: Optional[SimSpecs] = None):
        self.sc = scenario
        self.cfg = cfg
        self.cam = camera
        self.specs = specs or SimSpecs.from_config(cfg)
        self.ground = GroundModel(camera, cfg.mount.camera_height_m)
        self.t = 0.0
        self.travelled = 0.0
        self.rng = random.Random(seed)                  # camera detections
        # The sensors' noise has streams of its own, so how often they read
        # doesn't change the camera's detections (and the other way round).
        self._us_rng = random.Random(seed * 7919 + 1)
        self._radar_rng = random.Random(seed * 7919 + 2)
        self._events = sorted(scenario.events, key=lambda e: e[0])
        self._det_queue: List[List[Detection]] = []
        self._us_next, self._us_value = 0.0, None
        self.us_fresh = False             # did the last ultrasonic() call make a new reading?
        self._radar_next, self._radar_value = 0.0, []

    def pose(self) -> Pose:
        bounce = math.radians(self.sc.bounce_deg) * math.sin(2 * math.pi * 1.8 * self.t)
        if self.sc.user_speed <= 0:
            bounce = 0.0
        noise = math.radians(self.specs.imu_noise_deg) * math.sin(37.0 * self.t + 1.3)
        return Pose(math.radians(self.sc.pitch_deg) + bounce + noise, 0.0, from_imu=True,
                    timestamp=self.t)

    def true_pose(self) -> Pose:
        bounce = math.radians(self.sc.bounce_deg) * math.sin(2 * math.pi * 1.8 * self.t)
        if self.sc.user_speed <= 0:
            bounce = 0.0
        return Pose(math.radians(self.sc.pitch_deg) + bounce, 0.0, from_imu=True, timestamp=self.t)

    def step(self, dt: float) -> None:
        self.t += dt
        self.travelled += self.sc.user_speed * dt
        for o in self.sc.objects:
            if o.moves:
                df, dl = o.own_move(self.t - dt, self.t)
                o.forward += df - self.sc.user_speed * dt
                o.lateral += dl
                o.v_forward, o.v_lateral = o.speed_at(self.t)
                continue
            o.forward += (o.v_forward - self.sc.user_speed) * dt
            o.lateral += o.v_lateral * dt
        for r in self.sc.rear:
            if self.t >= r.appear_at:
                r.distance -= r.closing * dt     # goes past the user once below zero
        while self._events and self._events[0][0] <= self.t:
            _, fn = self._events.pop(0)
            fn(self)

    def _active(self, o: SimObject) -> bool:
        return o.appear_at <= self.t < o.vanish_at and o.forward > 0.15

    def _box(self, o: SimObject) -> Optional[Tuple[float, float, float, float]]:
        fs, ls, hs = [], [], []
        for df in (-0.1, 0.1):
            for dl in (-o.width / 2, o.width / 2):
                for h in (o.bottom, o.bottom + o.height):
                    fs.append(max(0.2, o.forward + df))
                    ls.append(o.lateral + dl)
                    hs.append(h)
        u, v, ok = self.ground.project(fs, ls, hs)
        if not np.all(ok):
            return None
        x1, x2 = float(np.min(u)), float(np.max(u))
        y1, y2 = float(np.min(v)), float(np.max(v))
        W, H = self.cam.width, self.cam.height
        if x2 < 0 or x1 >= W or y2 < 0 or y1 >= H:
            return None
        return (max(0.0, x1), max(0.0, y1), min(W - 1.0, x2), min(H - 1.0, y2))

    def _outline(self, o: SimObject) -> Optional[np.ndarray]:
        """The object's outline in the picture: the convex hull of its projected
        corners (an upright post leans in the tilted camera, so its bounding box
        would cover floor beside it)."""
        import cv2
        fs, ls, hs = [], [], []
        for df in (-0.1, 0.1):
            for dl in (-o.width / 2, o.width / 2):
                for h in (o.bottom, o.bottom + o.height):
                    fs.append(max(0.2, o.forward + df))
                    ls.append(o.lateral + dl)
                    hs.append(h)
        u, v, ok = self.ground.project(fs, ls, hs)
        if not np.all(ok):
            return None
        pts = np.stack([u, v], axis=1).astype(np.float32)
        return cv2.convexHull(pts).reshape(-1, 2)

    def render(self, pose: Pose, draw_objects: bool = True) -> np.ndarray:
        import cv2

        self.ground.set_pose(pose)
        W, H = self.cam.width, self.cam.height
        sky, road = (150, 140, 130), (95, 95, 95)
        if self.sc.sky is not None:
            sky = self.sc.sky
        if self.sc.dark:
            sky, road = (4, 4, 4), (3, 3, 3)
        img = np.zeros((H, W, 3), np.uint8)
        hv = int(np.clip(self.ground.horizon_v(), 0, H))
        img[:hv] = sky
        img[hv:] = road
        # texture so the frame is not "blurry" to the lens monitor
        noise = np.random.default_rng(int(self.t * 1000)).integers(0, 18, (H, W, 1), dtype=np.uint8)
        img = cv2.add(img, np.repeat(noise, 3, axis=2))
        if self.sc.dark:
            img = (img // 6).astype(np.uint8)
        if self.sc.zebra_at is not None:
            start = self.sc.zebra_at - self.travelled
            for k in range(8):
                f0 = start + k * 1.0
                self._ground_quad(img, f0, f0 + 0.5, -2.5, 2.5, (235, 235, 235))
        if self.sc.steps_at is not None:
            self._stairs(img, self.sc.steps_at - self.travelled)
        if self.sc.tiles_at is not None:
            start = self.sc.tiles_at - self.travelled
            for k in range(14):
                f0 = start + k * 0.3
                self._ground_quad(img, f0, f0 + 0.03, -1.2, 1.2, (45, 45, 45))
        for lat in self.sc.path_lines:
            self._ground_quad(img, 0.3, 20.0, lat - 0.02, lat + 0.02, (60, 200, 230))
        for o in sorted(self.sc.objects, key=lambda o: -o.forward):
            if not draw_objects:
                break
            if not self._active(o) or not o.visible:
                continue
            box = self._box(o)
            if box is None:
                continue
            x1, y1, x2, y2 = (int(v) for v in box)
            hull = self._outline(o)
            if hull is not None:
                cv2.fillConvexPoly(img, np.round(hull).astype(np.int32), o.colour)
            if o.light:
                lit = {"red": (40, 40, 255), "green": (170, 255, 60)}[o.light]
                cy = y1 + (y2 - y1) // 4 if o.light == "red" else y2 - (y2 - y1) // 4
                cv2.circle(img, ((x1 + x2) // 2, cy), max(2, (x2 - x1) // 3), lit, -1)
        return img

    def _stairs(self, img, start: float, n: int = 6, tread: float = 0.30, riser: float = 0.15,
                half: float = 1.0) -> None:
        """A real staircase going up: risers (darker) and treads (lighter)."""
        import cv2
        quads = []
        for k in range(n):
            f = start + k * tread
            z0, z1 = k * riser, (k + 1) * riser
            if f < 0.4:
                continue
            quads.append((f, [(f, -half, z0), (f, half, z0), (f, half, z1), (f, -half, z1)], (70, 70, 70)))
            quads.append((f + tread / 2, [(f, -half, z1), (f, half, z1), (f + tread, half, z1),
                                          (f + tread, -half, z1)], (150, 150, 150)))
        for _, quad, colour in sorted(quads, key=lambda q: -q[0]):   # far to near
            f, l, z = zip(*quad)
            u, v, ok = self.ground.project(list(f), list(l), list(z))
            if not np.all(ok):
                continue
            cv2.fillConvexPoly(img, np.stack([u, v], axis=1).astype(np.int32), colour)

    def _ground_quad(self, img, f0, f1, l0, l1, colour) -> None:
        import cv2

        if f1 <= 0.3:
            return
        f0 = max(f0, 0.3)
        u, v, ok = self.ground.project([f0, f0, f1, f1], [l0, l1, l1, l0])
        if not np.all(ok):
            return
        pts = np.stack([u, v], axis=1).astype(np.int32)
        cv2.fillConvexPoly(img, pts, colour)

    def depth_map(self, shape: Tuple[int, int] = (96, 128)) -> np.ndarray:
        """What a depth model on the AI HAT+ would output: relative depth with an
        unknown scale and offset, about 3% noise. Like the camera, it does not
        see glass. Call after render() so the pose matches the frame."""
        import cv2
        mh, mw = shape
        W, H = self.cam.width, self.cam.height
        vv, uu = np.mgrid[0:mh, 0:mw].astype(np.float64)
        uu, vv = (uu + 0.5) * W / mw, (vv + 0.5) * H / mh
        z = self.ground.ground_depth(uu, vv)
        z = np.where(np.isfinite(z), np.minimum(z, 40.0), 40.0)
        h = self.ground.h
        for o in sorted(self.sc.objects, key=lambda o: -o.forward):
            if not self._active(o) or not o.visible:
                continue
            box = self._box(o)
            if box is None:
                continue
            hull = self._outline(o)
            if hull is None:
                continue
            mask = np.zeros((mh, mw), np.uint8)
            cv2.fillConvexPoly(mask, np.round(hull * [mw / W, mh / H]).astype(np.int32), 1)
            # where each pixel's ray first meets the object's box (per-pixel depth,
            # like a real depth model, not one value for the whole object)
            ys, xs = np.nonzero(mask)
            if len(ys) == 0:
                continue
            qf, ql, qh = self.ground.point_from_depth(uu[ys, xs], vv[ys, xs], 1.0)
            qh = qh - h                                  # height change per unit depth
            lo = np.zeros_like(qf)
            hi = np.full_like(qf, 1e9)
            for q, a, b in ((qf, max(0.2, o.forward - 0.1), o.forward + 0.1),
                            (ql, o.lateral - o.width / 2, o.lateral + o.width / 2),
                            (qh, o.bottom - h, o.bottom + o.height - h)):
                with np.errstate(divide="ignore", invalid="ignore"):
                    t1 = np.where(np.abs(q) > 1e-9, a / q, np.where(a <= 0, -1e9, 1e9))
                    t2 = np.where(np.abs(q) > 1e-9, b / q, np.where(b >= 0, 1e9, -1e9))
                lo = np.maximum(lo, np.minimum(t1, t2))
                hi = np.minimum(hi, np.maximum(t1, t2))
            hit = (lo <= hi) & (lo > 0.05)
            zz = z[ys, xs]
            z[ys, xs] = np.where(hit, np.minimum(zz, lo), zz)
        noise = np.random.default_rng(int(self.t * 1000) + 7).normal(1.0, 0.03, z.shape)
        return 0.35 * z * noise + 0.8

    def detections(self) -> List[Detection]:
        """What the detector reports: misses small objects sometimes, boxes
        jitter, and results arrive `detect_latency_frames` frames late."""
        sp = self.specs
        out = []
        for o in self.sc.objects:
            if not self._active(o) or not o.visible or o.class_id is None:
                continue
            box = self._box(o)
            if box is None:
                continue
            h = box[3] - box[1]
            if h < sp.min_box_px:
                p = sp.p_detect_small
            elif h < 2.5 * sp.min_box_px:
                p = sp.p_detect_medium
            else:
                p = sp.p_detect_large
            if self.rng.random() > p:
                continue
            # (the messy camera's draws only when it is on: the clean camera's
            # random numbers, and so its results, stay exactly as they were)
            if sp.box_extra_miss_p > 0.0 and self.rng.random() < sp.box_extra_miss_p:
                continue
            # a jump first (the detector finds a different box), then that box wobbles
            if sp.box_top_jump_p > 0.0 and self.rng.random() < sp.box_top_jump_p:
                x1, y1, x2, y2 = box
                k = self.rng.uniform(sp.box_top_jump_lo, sp.box_top_jump_hi)
                box = (x1, y2 - (y2 - y1) * k, x2, y2)
            if sp.box_bottom_jump_p > 0.0 and self.rng.random() < sp.box_bottom_jump_p:
                x1, y1, x2, y2 = box
                m = sp.box_bottom_jump_max
                box = (x1, y1, x2, y2 + (y2 - y1) * self.rng.uniform(-m, m))
            j = sp.box_jitter_px
            box = tuple(b + self.rng.uniform(-j, j) for b in box)
            if sp.messy:
                # a real detector's boxes stay inside the picture (the clean
                # camera's don't, by up to the wobble, as they always did)
                W, H = self.cam.width - 1.0, self.cam.height - 1.0
                box = (min(max(box[0], 0.0), W), min(max(box[1], 0.0), H),
                       min(max(box[2], 0.0), W), min(max(box[3], 0.0), H))
            if box[2] - box[0] < 3 or box[3] - box[1] < 3:
                continue
            out.append(Detection(box=box, score=round(0.5 + 0.45 * p, 2), class_id=o.class_id))
        if sp.box_merge_p > 0.0 and len(out) > 1:
            out = self._merged(out)
        self._det_queue.append(out)
        if len(self._det_queue) > sp.detect_latency_frames:
            return self._det_queue.pop(0)
        return []

    def _merged(self, dets: List[Detection]) -> List[Detection]:
        """Two close boxes come as one now and then (box_merge_p): the box
        round both, with the bigger one's class and score."""
        out = list(dets)
        i = 0
        while i < len(out):
            j = i + 1
            while j < len(out):
                a, b = out[i], out[j]
                if _close_boxes(a.box, b.box) and self.rng.random() < self.specs.box_merge_p:
                    big = a if a.width * a.height >= b.width * b.height else b
                    box = (min(a.box[0], b.box[0]), min(a.box[1], b.box[1]),
                           max(a.box[2], b.box[2]), max(a.box[3], b.box[3]))
                    out[i] = Detection(box=box, score=big.score, class_id=big.class_id)
                    del out[j]
                    continue
                j += 1
            i += 1
        return out

    @contextmanager
    def _rewound(self, t: float):
        """The world as it was at time t (a little before self.t, within the last
        step), for a sensor reading taken between two frames. Everything in the
        world moves at a steady speed, so going back is exact; the state is put
        back exactly afterwards. (Scenario events only switch traffic lights,
        which neither sensor sees.)"""
        back = self.t - t
        saved = (self.t, self.travelled, [(o.forward, o.lateral) for o in self.sc.objects],
                 [r.distance for r in self.sc.rear])
        try:
            if back > 0:
                self.t = t
                self.travelled -= self.sc.user_speed * back
                for o in self.sc.objects:
                    if o.moves:            # exactly along its speed changes
                        df, dl = o.own_move(t, t + back)
                        o.forward -= df - self.sc.user_speed * back
                        o.lateral -= dl
                        continue
                    o.forward -= (o.v_forward - self.sc.user_speed) * back
                    o.lateral -= o.v_lateral * back
                for r in self.sc.rear:
                    if t >= r.appear_at:
                        r.distance += r.closing * back
            yield
        finally:
            self.t, self.travelled = saved[0], saved[1]
            for o, (f, lat) in zip(self.sc.objects, saved[2]):
                o.forward, o.lateral = f, lat
            for r, d in zip(self.sc.rear, saved[3]):
                r.distance = d

    def ultrasonic_readings(self) -> List[Tuple[float, float]]:
        """Every A02YYUW reading (time, metres) due since the last call, each
        taken at its own time (one every ultra_period_s), like the real sensor,
        which keeps sending at about 10 a second however slowly the frames come."""
        out = []
        while self._us_next <= self.t + 1e-9:
            t = self._us_next
            self._us_next = t + self.specs.ultra_period_s
            with self._rewound(t):
                m = self._measure_ultrasonic()
            if m is not None:                    # None: the sensor sent nothing
                out.append((t, m))
        return out

    def ultrasonic(self) -> Optional[float]:
        """A02YYUW reading: nearest thing inside the beam cone (glass included),
        else the echo off the ground, else an out-of-range value. ~10 per second."""
        self.us_fresh = False
        if self.t < self._us_next and self._us_value is not None:
            return self._us_value
        self._us_next = self.t + self.specs.ultra_period_s
        m = self._measure_ultrasonic()
        self.us_fresh = m is not None
        return self._us_value

    def _measure_ultrasonic(self) -> Optional[float]:
        """One reading now (also kept as _us_value), or None when the sensor
        sends nothing (ultra_silent_without_echo and no echo)."""
        # the sensor sits below the camera lens in the casing, and bobs up and
        # down with the chest while walking
        h = self.cfg.mount.camera_height_m - self.cfg.ultrasonic.below_camera_m
        if self.sc.user_speed > 0:
            h += self.specs.ultra_bob_m * math.sin(2 * math.pi * 1.8 * self.t + 0.7)
        axis = self.true_pose().pitch_rad + math.radians(self.cfg.ultrasonic.mount_pitch_deg)
        beam = math.radians(self.cfg.ultrasonic.half_beam_deg)
        best = None
        for o in self.sc.objects:
            if not self._active(o):
                continue
            r = self._echo_range(o, h, axis, beam)
            if r is not None and (best is None or r < best):
                best = r
        if best is None and self.specs.ultra_silent_without_echo:
            return None                                      # nothing sent
        if best is None:
            low_edge = axis + beam
            if low_edge > math.radians(2.0):
                echo = h / math.sin(low_edge)
                if echo <= self.specs.ultra_max_m:
                    best = echo
        if best is None:
            self._us_value = self.specs.ultra_max_m + 1.5   # nothing: out of range
        else:
            acc = 0.01 + 0.003 * best
            self._us_value = best + self._us_rng.uniform(-acc, acc)
        return self._us_value

    @staticmethod
    def _echo_range(o: "SimObject", h: float, axis: float, beam: float) -> Optional[float]:
        """Range to the nearest point of the object's front face that lies inside
        the beam cone. Like the real sensor, this is the straight-line (slant)
        distance, not the distance along the floor: a post beside the path or an
        awning above it reads further away than its forward distance."""
        def span(lo, hi, centre):
            pts = np.linspace(lo, hi, 9)
            return np.unique(np.append(pts, min(max(centre, lo), hi)))
        ys = span(o.lateral - o.width / 2, o.lateral + o.width / 2, 0.0)
        zs = span(o.bottom - h, o.bottom + o.height - h, 0.0)
        Y, Z = np.meshgrid(ys, zs)
        X = np.full_like(Y, max(o.forward, 0.05))
        rng = np.sqrt(X ** 2 + Y ** 2 + Z ** 2)
        # beam axis points forward and `axis` rad down
        cos_off = (X * math.cos(axis) - Z * math.sin(axis)) / rng
        inside = cos_off >= math.cos(beam)
        if not np.any(inside):
            return None
        return float(np.min(rng[inside]))

    def radar_targets(self) -> List[RadarTarget]:
        """LD2450 report: targets within range, +-60 deg sideways and +-35 deg up/down
        of where the pod is aimed (the user's own swinging arms included), with
        noise, up to 3 targets, ~10 per second."""
        if self.t < self._radar_next:
            return self._radar_value
        self._radar_next = self.t + self.specs.radar_period_s
        return self._measure_radar()

    def radar_reports(self) -> List[Tuple[float, List[RadarTarget]]]:
        """Every LD2450 report (time, targets) due since the last call, each at
        its own time (one every radar_period_s), like the real radar."""
        out = []
        while self._radar_next <= self.t + 1e-9:
            t = self._radar_next
            self._radar_next = t + self.specs.radar_period_s
            with self._rewound(t):
                out.append((t, self._measure_radar()))
        return out

    def _measure_radar(self) -> List[RadarTarget]:
        sp = self.specs
        out = []
        for d, lat, bottom, top in self._rear_things():
            if d > sp.radar_range_m or d < 0.1:
                continue
            if abs(math.degrees(math.atan2(lat, d))) > sp.radar_half_fov_deg:
                continue
            if not self._in_radar_vfov(d, bottom, top):
                continue
            d = d + self._radar_rng.gauss(0.0, sp.radar_noise_m)
            # sensor faces backward: its +x is the user's left
            out.append(RadarTarget(x_mm=int(-lat * 1000), y_mm=int(d * 1000),
                                   speed_cms=0, resolution_mm=360))
        out.sort(key=lambda tg: tg.y_mm)
        self._radar_value = out[:3]                   # the LD2450 reports up to 3 targets
        return self._radar_value

    def _in_radar_vfov(self, d: float, bottom: float, top: float) -> bool:
        """Does any part of something d m behind, from `bottom` to `top` above the
        ground, fall inside the radar's up/down coverage?"""
        rc = self.cfg.radar
        aim = -math.radians(rc.mount_pitch_deg)       # boresight elevation (+ = up)
        half = math.radians(self.specs.radar_half_vfov_deg)
        lo = math.atan2(bottom - rc.mount_height_m, d) - aim
        hi = math.atan2(top - rc.mount_height_m, d) - aim
        return hi >= -half and lo <= half

    def _rear_things(self):
        """(distance behind, lateral, bottom, top) of everything behind the radar,
        including the user's own arms, which swing behind the back while walking."""
        things = [(r.distance, r.lateral, r.bottom, r.bottom + r.height)
                  for r in self.sc.rear if self.t >= r.appear_at]
        if self.sc.user_speed > 0.2:
            body = self.cfg.mount.user_height_m
            sp = self.specs
            for side, phase in ((-1, 0.0), (1, math.pi)):
                swing = math.sin(2 * math.pi * sp.arm_swing_hz * self.t + phase)
                if swing > 0:                          # arm behind the body
                    d = 0.12 + (sp.arm_reach_m - 0.12) * swing
                    things.append((d, side * 0.22, 0.46 * body, 0.62 * body))   # hand to elbow
        return things


# ---------------------------------------------------------------------------
# Scenarios

def _set_light(name: str, colour: str):
    def fn(world: SimWorld):
        for o in world.sc.objects:
            if o.light:
                o.light = colour
    return fn


def scenarios() -> Dict[str, Scenario]:
    s = [
        Scenario("approach_person", "Walking toward a person standing still in the path.",
                 duration=8.0, objects=[SimObject(0, 9.0, 0.1)],
                 expect=["person ahead", "stop"]),
        Scenario("bicycle_fast", "A bicycle rides straight at the user at 5 m/s.",
                 duration=4.0, user_speed=0.0,
                 objects=[SimObject(1, 14.0, -0.2, v_forward=-5.0, width=0.6, height=1.6,
                                    colour=(40, 120, 40))],
                 expect=["stop"]),
        Scenario("person_passing", "A person walks across well ahead; the path is clear afterwards.",
                 duration=9.0, user_speed=0.0,
                 objects=[SimObject(0, 2.5, -2.0, v_lateral=1.2)],
                 expect=["person"], forbid=["stop"]),
        Scenario("glass_door", "Glass door: the camera sees nothing, only the ultrasonic sensor.",
                 duration=4.0, user_speed=0.8,
                 objects=[SimObject(None, 3.2, 0.0, width=1.0, height=2.0, visible=False)],
                 expect=["obstacle ahead"]),
        Scenario("rear_approach", "Something approaches fast from behind.",
                 duration=4.0, user_speed=1.0,
                 rear=[RearObject(distance=6.0, lateral=0.3, closing=3.5, appear_at=0.5)],
                 expect=["approaching from behind"]),
        Scenario("rear_bicycle_fast", "A bicycle at 7 m/s from behind: it moves about 0.7 m "
                 "between two radar reports, so it must still be followed.",
                 duration=3.0, user_speed=1.0,
                 rear=[RearObject(distance=6.0, lateral=0.3, closing=7.0, appear_at=0.5)],
                 expect=["approaching from behind"]),
        Scenario("traffic_light", "Standing at a crossing; the light changes red to green.",
                 duration=6.0, user_speed=0.0,
                 objects=[SimObject(9, 6.0, 0.3, width=0.35, height=0.9, bottom=2.0,
                                    colour=(20, 20, 20), light="red")],
                 events=[(3.0, _set_light("light", "green"))],
                 expect=["traffic light appears red", "traffic light appears green"]),
        Scenario("zebra", "Walking up to a zebra crossing.",
                 duration=4.0, user_speed=0.8, zebra_at=4.0,
                 expect=["zebra crossing"]),
        Scenario("steps", "A staircase going up, 3 m ahead.",
                 duration=4.5, user_speed=0.5, steps_at=3.0,
                 expect=["steps"]),
        Scenario("paving_lines", "Flat paving with lines every 30 cm: must not be called steps.",
                 duration=4.0, user_speed=0.8, tiles_at=1.0,
                 forbid=["steps"]),
        Scenario("signboard", "A signboard at head height, which YOLO does not recognise.",
                 duration=4.5, user_speed=0.8,
                 objects=[SimObject(None, 4.5, 0.1, width=1.2, height=0.5, bottom=1.5,
                                    colour=(40, 90, 200))],
                 expect=["obstacle"], expect_depth=["at head height"]),
        Scenario("blocked", "Something covers the lens.",
                 duration=4.0, user_speed=0.0, dark=True,
                 expect=["view blocked"], forbid=["path clear"]),
        Scenario("clear_after_person", "A person in the path steps aside; then the path is clear.",
                 duration=10.0, user_speed=0.0,
                 objects=[SimObject(0, 2.2, 0.0, vanish_at=4.0)],
                 expect=["person ahead", "path clear"]),
        Scenario("doorway", "Walking through a doorway: the frame top (2.05 m) is above the head, "
                 "so it must not be called an obstacle. (Side posts not modelled.)",
                 duration=5.0, user_speed=0.8,
                 objects=[SimObject(None, 3.0, 0.0, width=1.0, height=0.4, bottom=2.05,
                                    colour=(120, 100, 80))],
                 forbid=["obstacle", "stop"]),
        Scenario("covered_walkway", "Walking under a covered walkway with a 2.5 m roof "
                 "(roof beams every metre): no false obstacles overhead.",
                 duration=5.0, user_speed=0.8,
                 objects=[SimObject(None, float(d), 0.0, width=3.0, height=0.15, bottom=2.5,
                                    colour=(150, 150, 150)) for d in range(1, 9)],
                 forbid=["obstacle", "stop"]),
        Scenario("awning", "A low awning edge at forehead height (bottom 1.62 m) that YOLO does "
                 "not recognise: the user (1.70 m) walks into it, so it must get \"stop\".",
                 duration=6.5, user_speed=0.8,
                 objects=[SimObject(None, 4.5, 0.0, width=1.2, height=0.4, bottom=1.62,
                                    colour=(60, 110, 170))],
                 expect=["obstacle", "stop"]),
    ]
    s += _side_post_scenarios()
    s += _sudden_scenarios()
    for sc in s:
        if sc.name in STOP_IN_TIME:
            sc.stop_in_time = True
    return {sc.name: sc for sc in s}


# Scenarios whose "stop" is checked for timing: things a cane misses or that the
# camera can't see, which the ultrasonic sensor (and the hold) must catch in time.
STOP_IN_TIME = {"glass_door", "glass_door_framed", "pole_in_path", "awning", "awning_low", "awning_high",
                "sign_narrow", "awning_with_pillars", "sign_by_lamppost", "awning_over_tactile_strip",
                "branch_over_path", "sign_020", "sign_030", "sign_020_by_lamppost", "awning_like_sky",
                "awning_in_shadow", "step_out_25", "step_out_15", "step_out_toward", "step_out_side"}


STEP_OUT_AT = 1.0      # when the person in the doorway starts to step out (s)
STEP_SPEED = 1.5       # how fast they step sideways out of it (m/s)
DOOR_LAT = -0.95       # where they stand in the doorway: body edge 0.7 m left of the walking line


def _step_out(name: str, description: str, ahead: float, final_lat: float = 0.1,
              toward: float = 0.0, user_speed: float = 0.8) -> "Scenario":
    """A person hidden in a doorway beside the path steps out (sideways at
    STEP_SPEED) and stops at final_lat; they are in the path (body within
    0.55 m of the walking line, as SimSession._truth counts it) when `ahead`
    m away. toward > 0: from stepping out, they walk toward the user."""
    in_lat = 0.55 + 0.25                                   # centre where the body enters the path
    t_in = STEP_OUT_AT + (abs(DOOR_LAT) - in_lat) / STEP_SPEED
    t_stop = STEP_OUT_AT + (abs(DOOR_LAT) - abs(final_lat)) / STEP_SPEED
    forward0 = ahead + user_speed * t_in + toward * (t_in - STEP_OUT_AT)
    side = STEP_SPEED if final_lat > DOOR_LAT else -STEP_SPEED
    person = SimObject(0, forward0, DOOR_LAT, appear_at=STEP_OUT_AT,
                       moves=[(STEP_OUT_AT, -toward, side), (t_stop, -toward, 0.0)])
    closing = user_speed + toward
    duration = t_in + (ahead - 0.2) / closing + 0.3
    return Scenario(name, description, duration=round(duration, 2), user_speed=user_speed,
                    objects=[person], expect=["stop"], steps_in_at=t_in)


def _sudden_scenarios() -> List["Scenario"]:
    """Someone appears suddenly close: the camera track is new, so these check
    that alerts.camera_stop_min_history_s never makes a real "stop" late."""
    return [
        _step_out("step_out_25", "A person steps out of a doorway into the path 2.5 m ahead and "
                  "stands still: \"stop\" in time.", 2.5),
        _step_out("step_out_15", "A person steps out of a doorway into the path 1.5 m ahead and "
                  "stands still: \"stop\" in time.", 1.5),
        _step_out("step_out_toward", "A person steps out of a doorway 2.5 m ahead and walks toward "
                  "the user at 1 m/s: \"stop\" in time.", 2.5, toward=1.0),
        _step_out("step_out_side", "A person steps out of a doorway 2.5 m ahead and stands 0.5 m "
                  "left of the walking line (body edge 0.25 m from it), where the ultrasonic beam "
                  "misses them at first: \"stop\" in time.", 2.5, final_lat=-0.5),
    ]


POST_W = 0.15          # square linkway post / door frame, 15 cm across
SHOULDER_M = 0.23      # half an adult's shoulder width


def _post(forward: float, lateral: float, height: float = 2.5, width: float = POST_W) -> "SimObject":
    """A post standing on the floor. `lateral` is its centre; YOLO doesn't know posts."""
    return SimObject(None, forward, lateral, width=width, height=height, colour=(140, 140, 135))


def _linkway(walk_offset: float) -> List["SimObject"]:
    """A Singapore-style covered linkway: 2.5 m roof, 2.2 m between the post rows
    (centres), a post every 3 m on both sides. walk_offset: where the user walks,
    measured from the middle toward the left row."""
    half = 1.1
    objs = [SimObject(None, float(d), 0.0, width=2.6, height=0.15, bottom=2.5, colour=(150, 150, 150))
            for d in range(1, 16)]
    for d in range(2, 16, 3):
        objs.append(_post(float(d), -half + walk_offset))
        objs.append(_post(float(d), half + walk_offset))
    return objs


def _side_post_scenarios() -> List["Scenario"]:
    # 0.3 m between the shoulder (about 0.23 m from the walking line) and the
    # post's face, so the post's centre is 0.6 m from the walking line
    near = SHOULDER_M + 0.3 + POST_W / 2
    out = [
        Scenario("covered_linkway", "Walking along the middle of a covered linkway: 2.5 m roof, "
                 "posts 1.1 m either side every 3 m. Posts beside the path are not obstacles.",
                 duration=9.0, user_speed=1.0, objects=_linkway(0.0), forbid=["stop"]),
        Scenario("covered_linkway_near_posts", "The same linkway, walking 0.3 m from the left row of "
                 "posts (shoulder to post). A warning is allowed, \"stop\" is not.",
                 duration=9.0, user_speed=1.0, objects=_linkway(1.1 - near), forbid=["stop"]),
        Scenario("doorway_frames", "Walking through the middle of a 0.9 m wide doorway: side frames "
                 "(10 cm) and the frame top at 2.05 m. No \"stop\".",
                 duration=5.0, user_speed=0.8,
                 objects=[SimObject(None, 3.0, 0.0, width=1.1, height=0.1, bottom=2.05, colour=(120, 100, 80)),
                          _post(3.0, -0.5, height=2.05, width=0.1), _post(3.0, 0.5, height=2.05, width=0.1)],
                 forbid=["stop"]),
        Scenario("glass_door_framed", "A closed glass door in a 0.9 m door frame: the camera sees the "
                 "frame but not the glass. The frame must not explain the echo away: \"stop\".",
                 duration=4.5, user_speed=0.8,
                 objects=[SimObject(None, 3.2, 0.0, width=0.9, height=2.0, visible=False),
                          SimObject(None, 3.2, 0.0, width=1.1, height=0.1, bottom=2.05, colour=(120, 100, 80)),
                          _post(3.2, -0.5, height=2.05, width=0.1), _post(3.2, 0.5, height=2.05, width=0.1)],
                 expect=["obstacle ahead", "stop"]),
        Scenario("awning_with_pillars", "A shop awning at forehead height (bottom 1.62 m) held up by "
                 "pillars 0.7 m either side of the walking line: the pillars must not cancel the \"stop\".",
                 duration=6.5, user_speed=0.8,
                 objects=[SimObject(None, 4.5, 0.0, width=2.0, height=0.4, bottom=1.62, colour=(60, 110, 170)),
                          _post(4.5, -0.7, height=1.62), _post(4.5, 0.7, height=1.62)],
                 expect=["obstacle", "stop"]),
        Scenario("sign_by_lamppost", "A narrow sign at forehead height with a lamp post 0.6 m to its right, "
                 "both 4.5 m ahead: \"stop\".",
                 duration=6.5, user_speed=0.8,
                 objects=[SimObject(None, 4.5, 0.0, width=0.4, height=0.4, bottom=1.62, colour=(40, 90, 200)),
                          _post(4.6, 0.6, height=4.0, width=0.12)],
                 expect=["obstacle", "stop"]),
        Scenario("awning_over_tactile_strip", "The forehead-height awning over a path with a yellow "
                 "tactile strip (edges 0.3 m either side) and kerb lines 0.6 m out: floor lines must not "
                 "look like posts. \"stop\".",
                 duration=6.5, user_speed=0.8, path_lines=[-0.6, -0.3, 0.3, 0.6],
                 objects=[SimObject(None, 4.5, 0.0, width=1.2, height=0.4, bottom=1.62, colour=(60, 110, 170))],
                 expect=["obstacle", "stop"]),
        Scenario("awning_low", "An awning edge at head height (bottom 1.40 m): must get \"stop\".",
                 duration=6.5, user_speed=0.8,
                 objects=[SimObject(None, 4.5, 0.0, width=1.2, height=0.4, bottom=1.40, colour=(60, 110, 170))],
                 expect=["obstacle", "stop"]),
        Scenario("awning_high", "An awning edge just above a 1.70 m user's head (bottom 1.75 m): hair, a "
                 "hat or a wrong height setting would hit it, so it must still get \"stop\".",
                 duration=6.5, user_speed=0.8,
                 objects=[SimObject(None, 4.5, 0.0, width=1.2, height=0.4, bottom=1.75, colour=(60, 110, 170))],
                 expect=["obstacle", "stop"]),
        Scenario("sign_narrow", "A narrow sign, 0.4 m wide, at forehead height (bottom 1.62 m): \"stop\".",
                 duration=6.5, user_speed=0.8,
                 objects=[SimObject(None, 4.5, 0.0, width=0.4, height=0.4, bottom=1.62, colour=(40, 90, 200))],
                 expect=["obstacle", "stop"]),
    ]
    out += _head_height_scenarios()
    for lat in (0.5, 0.7, 0.9, 1.2):
        out.append(Scenario(f"post_beside_{int(round(lat * 100)):03d}",
                            f"A single post (centre) {lat:.1f} m to the right of the walking line. "
                            "No \"stop\"" + (", and if possible no warning." if lat >= 0.8 else "."),
                            duration=5.5, user_speed=1.0, objects=[_post(5.0, lat)], forbid=["stop"]))
    return out


SKY = (150, 140, 130)  # the simulator's default sky colour (BGR)


def _sign(forward: float, width: float, colour=(40, 90, 200)) -> "SimObject":
    """A hanging sign at forehead height (bottom 1.62 m, 0.3 m tall)."""
    return SimObject(None, forward, 0.0, width=width, height=0.3, bottom=1.62, colour=colour)


def _head_height_scenarios() -> List["Scenario"]:
    """Things a cane misses that must get "stop" in time, and things that try to
    fool the camera check that drops the ultrasonic hold (exitcheck.py)."""
    lamp = _post(4.6, 0.6, height=4.0, width=0.12)
    return [
        Scenario("pole_in_path", "A pole (10 cm) in the middle of the path, which YOLO does not know: "
                 "\"stop\" in time.",
                 duration=6.5, user_speed=0.8, objects=[_post(5.0, 0.0, width=0.10)],
                 expect=["obstacle", "stop"]),
        Scenario("person_walking_toward", "A person walks toward the user at 1 m/s while the user "
                 "walks at 0.8 m/s: \"stop\" in time.",
                 duration=4.0, user_speed=0.8, objects=[SimObject(0, 9.0, 0.1, v_forward=-1.0)],
                 expect=["person ahead", "stop"]),
        Scenario("branch_over_path", "A tree branch (7 cm thick) across the path at forehead height "
                 "(bottom 1.62 m), its trunk 0.6 m beside the walking line: \"stop\".",
                 duration=6.5, user_speed=0.8,
                 objects=[SimObject(None, 4.5, 0.0, width=2.4, height=0.07, bottom=1.62, colour=(40, 60, 80)),
                          SimObject(None, 4.5, 0.6 + 0.15, width=0.3, height=4.0, colour=(45, 70, 95))],
                 expect=["obstacle", "stop"]),
        Scenario("sign_020", "A hanging sign only 0.2 m wide at forehead height: \"stop\".",
                 duration=6.5, user_speed=0.8, objects=[_sign(4.5, 0.2)], expect=["obstacle", "stop"]),
        Scenario("sign_030", "A hanging sign 0.3 m wide at forehead height: \"stop\".",
                 duration=6.5, user_speed=0.8, objects=[_sign(4.5, 0.3)], expect=["obstacle", "stop"]),
        Scenario("sign_020_by_lamppost", "A hanging sign 0.2 m wide at forehead height with a lamp post "
                 "0.6 m to its right: \"stop\".",
                 duration=6.5, user_speed=0.8, objects=[_sign(4.5, 0.2), lamp], expect=["obstacle", "stop"]),
        Scenario("awning_like_sky", "An awning edge at forehead height exactly as bright as the sky "
                 "behind it (no visible edge): \"stop\".",
                 duration=6.5, user_speed=0.8,
                 objects=[SimObject(None, 4.5, 0.0, width=1.2, height=0.4, bottom=1.62, colour=SKY)],
                 expect=["obstacle", "stop"]),
        Scenario("awning_in_shadow", "A dark awning at forehead height in deep shadow, in front of a "
                 "dark arcade (no visible edge): \"stop\".",
                 duration=6.5, user_speed=0.8, sky=(28, 28, 30),
                 objects=[SimObject(None, 4.5, 0.0, width=1.2, height=0.4, bottom=1.62, colour=(26, 26, 28))],
                 expect=["obstacle", "stop"]),
    ]
