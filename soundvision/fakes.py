"""Stand-ins for the Pi's sensors, so the hardware checks, the soak test and
recordings also run on a laptop (`--laptop`). They send the same bytes as the
real parts, through the same parsers.

  FakeUltrasonicStream  A02YYUW frames: walking up to a wall and back
  FakeRadarStream       LD2450 frames: a person walks away to 8 m behind the
                        wearer and back, plus short-lived ghosts
  FakeImu               chest bounce around the configured tilt
"""
from __future__ import annotations

import math
import random
import threading
import time
from typing import Callable, List, Optional

from .config import MountConfig
from .sensors.radar import Radar, encode_frame
from .sensors.ultrasonic import Ultrasonic
from .types import Pose


def a02_frame(mm: int) -> bytes:
    mm = max(0, min(int(mm), 0xFFFF))
    h, l = mm >> 8, mm & 0xFF
    return bytes([0xFF, h, l, (0xFF + h + l) & 0xFF])


def walk_out_and_back(t: float, period_s: float = 30.0, near: float = 0.5, far: float = 8.0) -> float:
    """Distance of someone walking from `near` to `far` and back every period."""
    ph = (t % period_s) / period_s
    tri = 2 * ph if ph < 0.5 else 2 * (1 - ph)
    return near + (far - near) * tri


class _Stream:
    rate_hz = 10.0

    def __init__(self, clock: Callable[[], float] = time.monotonic, seed: int = 1):
        self.clock = clock
        self.rng = random.Random(seed)
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self.t0 = clock()

    def bytes_at(self, t: float) -> bytes:
        raise NotImplementedError

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True, name=type(self).__name__)
        self._thread.start()
        return self

    def _loop(self) -> None:
        while self._running:
            self.feed(self.bytes_at(self.clock() - self.t0))
            time.sleep(1.0 / self.rate_hz)

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)


class FakeUltrasonicStream(_Stream):
    """Walking up to a wall from 4 m to 0.4 m and back, every 20 s."""

    def __init__(self, sensor: Ultrasonic, **kw):
        super().__init__(**kw)
        self.sensor = sensor
        self.feed = sensor._on_bytes

    def feed_at(self, t: float) -> None:
        """Send the reading for time t, stamped t (tests, no waiting)."""
        for mm in self.sensor.parser.feed(self.bytes_at(t)):
            self.sensor.push(mm / 1000.0, t=t)

    def bytes_at(self, t: float) -> bytes:
        d = walk_out_and_back(t, 20.0, 0.4, 4.0) + self.rng.uniform(-0.01, 0.01)
        return a02_frame(int(d * 1000))


class FakeRadarStream(_Stream):
    """Someone walks from 0.5 to 8 m behind and back every `period_s`; the
    LD2450 loses them past `range_m`. Now and then a ghost appears for one
    or two reports (rain, leaves, the wearer's arm)."""

    def __init__(self, radar: Radar, period_s: float = 30.0, range_m: float = 7.0, **kw):
        super().__init__(**kw)
        self.radar = radar
        self.feed = radar._on_bytes
        self.period_s = period_s
        self.range_m = range_m
        self._ghost_left = 0
        self._ghost = (0, 0)

    def targets_at(self, t: float) -> List[tuple]:
        d = walk_out_and_back(t, self.period_s)
        out = []
        if d <= self.range_m:
            x = 0.3 + self.rng.gauss(0, 0.05)
            out.append((int(x * 1000), int((d + self.rng.gauss(0, 0.07)) * 1000), -50))
        if self._ghost_left == 0 and self.rng.random() < 0.03:
            self._ghost_left = self.rng.choice([1, 2])
            self._ghost = (int(self.rng.uniform(-1500, 1500)), int(self.rng.uniform(300, 5000)))
        if self._ghost_left > 0:
            self._ghost_left -= 1
            out.append((self._ghost[0], self._ghost[1], 0))
        return out[:3]

    def bytes_at(self, t: float) -> bytes:
        return encode_frame(self.targets_at(t))

    def feed_at(self, t: float) -> None:
        """Send the report for time t, stamped t (tests, no waiting)."""
        for targets in self.radar.parser.feed(self.bytes_at(t)):
            self.radar.push(targets, t=t)


class FakeImu:
    """Looks like an MPU6050 to PoseSource: chest bounce around the tilt."""

    def __init__(self, mount: MountConfig, clock: Callable[[], float] = time.monotonic,
                 bounce_deg: float = 1.5):
        self.mount = mount
        self.clock = clock
        self.bounce_deg = bounce_deg
        self.t0 = clock()

    def start(self) -> "FakeImu":
        return self

    def pose(self, now: float, max_age: float = 0.3) -> Pose:
        t = now - self.t0
        pitch = math.radians(self.mount.nominal_pitch_deg
                             + self.bounce_deg * math.sin(2 * math.pi * 1.8 * t))
        return Pose(pitch, 0.0, from_imu=True, timestamp=now)

    def stop(self) -> None:
        pass


class SizeLimitedLightDetector:
    """Detector stand-in that finds the simulator's traffic lights in any
    picture (the whole frame or the zoomed crop) by their lit lamp and dark
    housing, but, like YOLO, misses a light whose box is under `min_px` tall
    once the picture is scaled to the detector's 640 x 640 input. Used to
    measure what the traffic light zoom gains (bench_modules.py zoom, tests)."""

    def __init__(self, min_px: float = 12.0, input_px: int = 640):
        self.min_px = min_px
        self.input_px = input_px
        self.calls = 0

    def detect(self, frame_bgr):
        import cv2
        import numpy as np

        from .types import TRAFFIC_LIGHT_ID, Detection

        self.calls += 1
        h, w = frame_bgr.shape[:2]
        scale = min(self.input_px / w, self.input_px / h)
        b, g, r = (frame_bgr[..., i].astype(np.int16) for i in range(3))
        lamp = ((r > 200) & (g < 120) & (b < 120)) | ((g > 200) & (r < 120))
        dark = (r < 45) & (g < 45) & (b < 45)
        n, labels, stats, _ = cv2.connectedComponentsWithStats((lamp | dark).astype(np.uint8), 8)
        out = []
        for k in range(1, n):
            x, y, bw, bh, area = stats[k]
            if not lamp[labels == k].any() or bh * scale < self.min_px or bh < 2 * bw / 3:
                continue
            out.append(Detection(box=(float(x), float(y), float(x + bw - 1), float(y + bh - 1)),
                                 score=0.8, class_id=TRAFFIC_LIGHT_ID))
        return out

    def close(self) -> None:
        pass


def write_sim_video(path: str, scenario: str = "approach_person", seconds: float = 3.0,
                    fps: float = 10.0, light_zoom_light: bool = False) -> str:
    """A short upright video of a simulator scenario, for laptop runs of the
    camera checks (check_hardware.py ... --video FILE) and their tests."""
    import copy

    import cv2

    from .config import load_config
    from .geometry import CameraModel
    from .sim import SimWorld, scenarios

    cfg = load_config(None)
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    sc = copy.deepcopy(scenarios()[scenario])
    sc.pitch_deg = cfg.mount.nominal_pitch_deg
    world = SimWorld(sc, cfg, cam)
    out = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), fps, (cam.width, cam.height))
    for _ in range(int(seconds * fps)):
        world.step(1.0 / fps)
        out.write(world.render(world.pose()))
    out.release()
    return str(path)
