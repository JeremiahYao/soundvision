"""Simulator: scripted scenes for testing the whole pipeline without hardware.

The world is drawn from the camera's point of view with the same geometry
the pipeline uses, the "detector" reports the boxes of the drawn objects, and
the ultrasonic sensor and rear radar get readings from the same world. Time
is virtual, so a 10-second scenario runs in well under a second.

Run one:  python -m soundvision --sim approach_person
List all: python -m soundvision --sim list
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from .config import Config
from .geometry import CameraModel, GroundModel
from .sensors.radar import RadarTarget
from .types import Detection, Pose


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


@dataclass
class RearObject:
    distance: float
    lateral: float
    closing: float                   # m/s toward the user
    appear_at: float = 0.0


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
    dark: bool = False
    pitch_deg: float = 10.0
    bounce_deg: float = 1.5                  # chest bounce while walking
    events: List[Tuple[float, Callable[["SimWorld"], None]]] = field(default_factory=list)
    expect: List[str] = field(default_factory=list)       # phrases that must be heard
    forbid: List[str] = field(default_factory=list)       # phrases that must not be heard


class SimWorld:
    def __init__(self, scenario: Scenario, cfg: Config, camera: CameraModel, seed: int = 1):
        self.sc = scenario
        self.cfg = cfg
        self.cam = camera
        self.ground = GroundModel(camera, cfg.mount.camera_height_m)
        self.t = 0.0
        self.travelled = 0.0
        self.rng = random.Random(seed)
        self._events = sorted(scenario.events, key=lambda e: e[0])

    def pose(self) -> Pose:
        bounce = math.radians(self.sc.bounce_deg) * math.sin(2 * math.pi * 1.8 * self.t)
        return Pose(math.radians(self.sc.pitch_deg) + (bounce if self.sc.user_speed > 0 else 0.0),
                    0.0, from_imu=True, timestamp=self.t)

    def step(self, dt: float) -> None:
        self.t += dt
        self.travelled += self.sc.user_speed * dt
        for o in self.sc.objects:
            o.forward += (o.v_forward - self.sc.user_speed) * dt
            o.lateral += o.v_lateral * dt
        for r in self.sc.rear:
            if self.t >= r.appear_at:
                r.distance = max(0.2, r.distance - r.closing * dt)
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

    def render(self, pose: Pose) -> np.ndarray:
        import cv2

        self.ground.set_pose(pose)
        W, H = self.cam.width, self.cam.height
        sky, road = (150, 140, 130), (95, 95, 95)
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
            start = self.sc.steps_at - self.travelled
            for k in range(6):
                f0 = start + k * 0.3
                self._ground_quad(img, f0, f0 + 0.04, -1.0, 1.0, (30, 30, 30))
        for o in sorted(self.sc.objects, key=lambda o: -o.forward):
            if not self._active(o) or not o.visible:
                continue
            box = self._box(o)
            if box is None:
                continue
            x1, y1, x2, y2 = (int(v) for v in box)
            cv2.rectangle(img, (x1, y1), (x2, y2), o.colour, -1)
            if o.light:
                lit = {"red": (40, 40, 255), "green": (170, 255, 60)}[o.light]
                cy = y1 + (y2 - y1) // 4 if o.light == "red" else y2 - (y2 - y1) // 4
                cv2.circle(img, ((x1 + x2) // 2, cy), max(2, (x2 - x1) // 3), lit, -1)
        return img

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

    def detections(self) -> List[Detection]:
        out = []
        for o in self.sc.objects:
            if not self._active(o) or not o.visible or o.class_id is None:
                continue
            box = self._box(o)
            if box is None:
                continue
            j = 1.5
            box = tuple(b + self.rng.uniform(-j, j) for b in box)
            if box[2] - box[0] < 3 or box[3] - box[1] < 3:
                continue
            out.append(Detection(box=box, score=0.8, class_id=o.class_id))
        return out

    def ultrasonic(self) -> Optional[float]:
        """Nearest object in a narrow beam straight ahead (glass included)."""
        best = None
        for o in self.sc.objects:
            if not self._active(o):
                continue
            if abs(o.lateral) - o.width / 2 > 0.3:
                continue
            if o.bottom > self.cfg.mount.camera_height_m + 0.3:
                continue
            if best is None or o.forward < best:
                best = o.forward
        if best is None or best > 4.5:
            return 6.0   # nothing: sensor reports a long reading (dropped as out of range)
        return best + self.rng.uniform(-0.02, 0.02)

    def radar_targets(self) -> List[RadarTarget]:
        out = []
        for r in self.sc.rear:
            if self.t < r.appear_at:
                continue
            # sensor faces backward: its +x is the user's left
            out.append(RadarTarget(x_mm=int(-r.lateral * 1000), y_mm=int(r.distance * 1000),
                                   speed_cms=0, resolution_mm=360))
        return out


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
        Scenario("traffic_light", "Standing at a crossing; the light changes red to green.",
                 duration=6.0, user_speed=0.0,
                 objects=[SimObject(9, 6.0, 0.3, width=0.35, height=0.9, bottom=2.0,
                                    colour=(20, 20, 20), light="red")],
                 events=[(3.0, _set_light("light", "green"))],
                 expect=["traffic light appears red", "traffic light appears green"]),
        Scenario("zebra", "Walking up to a zebra crossing.",
                 duration=4.0, user_speed=0.8, zebra_at=4.0,
                 expect=["zebra crossing"]),
        Scenario("steps", "Steps ahead in the walking path.",
                 duration=3.0, user_speed=0.5, steps_at=3.0,
                 expect=["steps"]),
        Scenario("blocked", "Something covers the lens.",
                 duration=4.0, user_speed=0.0, dark=True,
                 expect=["view blocked"], forbid=["path clear"]),
        Scenario("clear_after_person", "A person in the path steps aside; then the path is clear.",
                 duration=10.0, user_speed=0.0,
                 objects=[SimObject(0, 2.2, 0.0, vanish_at=4.0)],
                 expect=["person ahead", "path clear"]),
    ]
    return {sc.name: sc for sc in s}
