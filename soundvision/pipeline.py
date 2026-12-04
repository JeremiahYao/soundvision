"""One pass of the SoundVision pipeline per camera frame.

    capture -> detect -> track -> distance (geometry or depth) -> corridor
    -> time to collision -> specialist modules -> monitors -> alert engine -> audio

The same Pipeline runs on the Pi, on a laptop and inside the simulator; only
the parts passed in differ.
"""
from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Sequence

import numpy as np

from .alerts import AlertEngine, BeepState
from .config import Config
from .depth import DepthPipeline, DepthResult
from .detector import Detector
from .geometry import CameraModel, GroundModel
from .modules.ground_patterns import GroundPatternModule
from .modules.traffic_light import TrafficLightModule
from .monitors import Monitors
from .perception import SceneBuilder
from .sensors.buttons import ButtonEvents
from .sensors.imu import PoseSource
from .sensors.radar import Radar
from .sensors.ultrasonic import Ultrasonic
from .tracker import Track, Tracker
from .types import Alert, Detection, Scene, SystemStatus

log = logging.getLogger(__name__)


@dataclass
class StepResult:
    scene: Scene
    status: SystemStatus
    alerts: List[Alert]
    beep: Optional[BeepState]
    tracks: List[Track]
    depth: Optional[DepthResult]
    detections: List[Detection] = field(default_factory=list)


class Pipeline:
    def __init__(self, cfg: Config, camera: CameraModel, detector: Optional[Detector],
                 audio, pose_source: PoseSource, start_time: float,
                 depth: Optional[DepthPipeline] = None, ultrasonic: Optional[Ultrasonic] = None,
                 radar: Optional[Radar] = None, buttons: Optional[ButtonEvents] = None,
                 read_hw: bool = True):
        self.cfg = cfg
        self.camera = camera
        self.ground = GroundModel(camera, cfg.mount.camera_height_m)
        self.detector = detector
        self.audio = audio
        self.pose_source = pose_source
        self.depth = depth
        self.ultrasonic = ultrasonic
        self.radar = radar
        self.buttons = buttons or ButtonEvents()
        self.tracker = Tracker()
        self.builder = SceneBuilder(cfg, self.ground, (camera.height, camera.width))
        self.lights = TrafficLightModule(cfg.modules) if cfg.modules.traffic_light else None
        self.patterns = (GroundPatternModule(cfg.modules, cfg.corridor)
                         if (cfg.modules.zebra or cfg.modules.steps) else None)
        self.monitors = Monitors(cfg.monitors, cfg.mount, start_time, read_hw=read_hw)
        self.engine = AlertEngine(cfg)
        self.frame_no = 0
        self.last: Optional[StepResult] = None
        self.recent: List[Alert] = []
        self._dets: List[Detection] = []
        self._alert_log = None
        if cfg.system.log_alerts:
            try:
                Path(cfg.system.log_dir).mkdir(parents=True, exist_ok=True)
                self._alert_log = open(Path(cfg.system.log_dir) / "alerts.log", "a", encoding="utf-8")
            except OSError as exc:
                log.warning("cannot write alert log: %s", exc)

    def step(self, frame: Optional[np.ndarray], now: float,
             detections: Optional[Sequence[Detection]] = None,
             depth_rel: Optional[np.ndarray] = None) -> StepResult:
        """Process one frame. The simulator can pass `detections` and a relative
        depth map `depth_rel` instead of running the AI models."""
        self.frame_no += 1
        pose = self.pose_source.get(now)
        self.ground.set_pose(pose)

        if frame is not None:
            self.monitors.frame(now)
            if detections is not None:
                self._dets = list(detections)
            elif self.detector is not None and (self.frame_no - 1) % max(1, self.cfg.detector.every_n_frames) == 0:
                self._dets = self.detector.detect(frame)
        dets = self._dets if frame is not None else []
        tracks = self.tracker.update(dets, now, math.hypot(self.camera.width, self.camera.height))

        depth_res = None
        if self.depth is not None and frame is not None:
            try:
                depth_res = self.depth.process(frame, self.ground, dets, now, rel=depth_rel)
            except Exception as exc:
                log.warning("depth failed: %s", exc)

        us_m, us_ok = None, False
        if self.ultrasonic is not None:
            us_ok = self.ultrasonic.is_working(now)
            us_angle = pose.pitch_rad
            us_m = self.ultrasonic.obstacle_distance(now, us_angle, self.cfg.mount.camera_height_m)
        radar_obs = self.radar.obstacles(now) if self.radar is not None else []

        scene = self.builder.build(now, pose, tracks, depth_res, self.depth, us_m, us_ok, radar_obs)

        events = []
        if frame is not None:
            if self.lights is not None:
                ev = self.lights.update(tracks, frame, now)
                if ev:
                    events.append(ev)
            if self.patterns is not None:
                mask = [t.det.box for t in tracks]
                events.extend(self.patterns.update(frame, self.ground, mask, now))

        status = self.monitors.update(now, frame, pose)
        alerts, beep = self.engine.update(scene, status, events, now)

        for ev in self.buttons.drain():
            alerts.extend(self.engine.on_button(ev, scene, status, status.battery_pct, now))

        for a in alerts:
            self.audio.play(a)
            self._log(a, now)
        if beep is None:
            self.audio.set_beep(None)
        else:
            self.audio.set_beep(beep.interval_s, beep.pan)

        self.recent = (self.recent + alerts)[-10:]
        self.last = StepResult(scene, status, alerts, beep, tracks, depth_res, list(dets))
        return self.last

    def say(self, alert: Alert, now: float) -> None:
        self.audio.play(alert)
        self._log(alert, now)

    def _log(self, alert: Alert, now: float) -> None:
        if self._alert_log is None:
            return
        import time as _t
        stamp = _t.strftime("%Y-%m-%d %H:%M:%S")
        self._alert_log.write(f"{stamp}\t{now:.2f}\t{alert.priority.name}\t{alert.text}\n")
        self._alert_log.flush()

    def close(self) -> None:
        if self._alert_log is not None:
            self._alert_log.close()
