"""Is the far-traffic-light zoom worth it? (modules.light_zoom)

far_light_walk(): in the simulator, walk toward a red light from far away
with a detector stand-in that misses lights under 12 px (like YOLO), with the
zoom off and on. Reports where the light is first found and first announced.

LiveLightCheck: on live camera frames (check_hardware.py lights), runs the
real detector on the whole frame and on the zoomed area, and reports the
frame rate and the traffic lights found each way.
"""
from __future__ import annotations

import math
import time
from typing import Dict, List, Optional

import numpy as np

from .config import Config, load_config
from .geometry import CameraModel, GroundModel
from .types import TRAFFIC_LIGHT_ID, Pose


def far_light_walk(zoom: bool, start_m: float = 40.0, speed: float = 1.2, seed: int = 1,
                   light: str = "red", cfg: Optional[Config] = None, every: int = 3,
                   head_m: float = 0.9) -> Dict:
    """Walk toward a traffic light (head `head_m` tall: 0.9 m for a vehicle
    light, about 0.5 m for a pedestrian signal; 2.0 m up, 0.3 m to the right)
    until 6 m away. Returns the true distance when the light was first
    detected, when anything about it was first said, when its colour was first
    said, and detector runs per frame."""
    from .audio import RecordingAudio
    from .fakes import SizeLimitedLightDetector
    from .pipeline import Pipeline
    from .sensors.imu import PoseSource
    from .sim import Scenario, SimObject, SimWorld

    cfg = cfg or load_config(None)
    cfg.modules.light_zoom = zoom
    cfg.modules.light_zoom_every = every
    cfg.system.log_alerts = False
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    sc = Scenario("far_light", "", duration=(start_m - 6.0) / speed, user_speed=speed,
                  pitch_deg=cfg.mount.nominal_pitch_deg,
                  objects=[SimObject(9, start_m, 0.3, width=0.39 * head_m, height=head_m, bottom=2.0,
                                     colour=(20, 20, 20), light=light)])
    world = SimWorld(sc, cfg, cam, seed=seed)
    det = SizeLimitedLightDetector()
    audio = RecordingAudio()

    class P(PoseSource):
        def get(self, now):
            return world.pose()
    pipe = Pipeline(cfg, cam, det, audio, P(cfg.mount), 0.0, read_hw=False)
    fps = 15.0
    first_seen = first_said = first_colour = None
    frames = 0
    while world.t < sc.duration:
        world.step(1.0 / fps)
        audio.set_time(world.t)
        res = pipe.step(world.render(world.pose()), world.t)
        frames += 1
        d = sc.objects[0].forward
        if first_seen is None and any(x.class_id == TRAFFIC_LIGHT_ID for x in res.detections):
            first_seen = d
        said = [a.text for a in res.alerts if a.text.startswith("traffic light")]
        if first_said is None and said:
            first_said = d
        if first_colour is None and any("appears" in t for t in said):
            first_colour = d
    pipe.close()
    texts = [t for _, k, t in audio.events if t.startswith("traffic light")]
    return {"zoom": zoom, "first_seen_m": first_seen, "first_said_m": first_said,
            "first_colour_m": first_colour, "said": texts,
            "detector_runs_per_frame": round(det.calls / max(frames, 1), 2)}


def light_phrases_in_scenarios(zoom: bool, seed: int = 1) -> Dict[str, List[str]]:
    """Every simulator scenario with the frame-based light detector stand-in
    (so the zoom really runs): which traffic light phrases are said. Only
    traffic lights are detected, so other expectations don't apply here."""
    import copy

    from .fakes import SizeLimitedLightDetector
    from .sim import scenarios
    from .simsession import SimSession

    out = {}
    for name, sc in scenarios().items():
        cfg = load_config(None)
        cfg.modules.light_zoom = zoom
        sc = copy.deepcopy(sc)
        sc.pitch_deg = cfg.mount.nominal_pitch_deg
        s = SimSession(sc, cfg, seed=seed, frame_detector=SizeLimitedLightDetector())
        s.run()
        out[name] = [t for _, _, t in s.audio.events if t.startswith("traffic light")]
        s.close()
    return out


class LiveLightCheck:
    """Run the detector with and without the zoom on live frames."""

    def __init__(self, detector, camera: CameraModel, cfg: Config):
        self.det = detector
        self.ground = GroundModel(camera, cfg.mount.camera_height_m)
        self.every = max(1, cfg.modules.light_zoom_every)
        self.t_main: List[float] = []
        self.t_zoom: List[float] = []
        self.lights_main = 0           # light detections, whole frame only
        self.lights_with = 0           # whole frame plus zoom (duplicates removed)
        self.frames_main = 0           # frames with at least one light
        self.frames_with = 0
        self.best = None               # (zoom lights, crop picture) to save

    def frame(self, frame: np.ndarray, pose: Pose) -> None:
        from .pipeline import merge_light_detections, zoom_lights, zoom_region

        self.ground.set_pose(pose)
        t0 = time.perf_counter()
        main = self.det.detect(frame)
        t1 = time.perf_counter()
        zoom = zoom_lights(self.det, frame, self.ground)
        t2 = time.perf_counter()
        self.t_main.append(t1 - t0)
        self.t_zoom.append(t2 - t1)
        lm = [d for d in main if d.class_id == TRAFFIC_LIGHT_ID]
        lw = [d for d in merge_light_detections(main, zoom) if d.class_id == TRAFFIC_LIGHT_ID]
        self.lights_main += len(lm)
        self.lights_with += len(lw)
        self.frames_main += bool(lm)
        self.frames_with += bool(lw)
        region = zoom_region(frame.shape[:2], self.ground)
        if region is not None and (self.best is None or len(zoom) > self.best[0]):
            self.best = (len(zoom), self._picture(frame, region, zoom))

    @staticmethod
    def _picture(frame, region, zoom) -> np.ndarray:
        import cv2
        x0, y0, x1, y1 = region
        crop = frame[y0:y1, x0:x1].copy()
        for d in zoom:
            a, b, c, e = (int(round(v)) for v in d.box)
            cv2.rectangle(crop, (a - x0, b - y0), (c - x0, e - y0), (0, 255, 255), 1)
        return cv2.resize(crop, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_NEAREST)

    def report(self) -> Dict:
        n = len(self.t_main)
        if n == 0:
            return {"frames": 0}
        main = float(np.mean(self.t_main))
        zoom = float(np.mean(self.t_zoom))
        return {
            "frames": n,
            "detector_ms": round(1000 * main, 1),
            "zoom_ms": round(1000 * zoom, 1),
            # detector only; the whole pipeline is slower (see soak)
            "fps_without_zoom": round(1.0 / main, 1) if main > 0 else math.inf,
            "fps_with_zoom": round(1.0 / (main + zoom / self.every), 1) if main > 0 else math.inf,
            "lights_without_zoom": self.lights_main, "lights_with_zoom": self.lights_with,
            "frames_with_a_light_without_zoom": self.frames_main,
            "frames_with_a_light_with_zoom": self.frames_with,
        }
