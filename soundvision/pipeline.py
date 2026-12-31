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
from .modules.ground_patterns import BackgroundGroundPatterns, GroundPatternModule
from .modules.traffic_light import TrafficLightModule
from .monitors import Monitors
from .perception import SceneBuilder
from .sensors.buttons import ButtonEvents
from .sensors.imu import PoseSource
from .sensors.radar import Radar
from .sensors.ultrasonic import Ultrasonic
from .timing import TIMER as T
from .tracker import Track, Tracker
from .types import TRAFFIC_LIGHT_ID, Alert, Detection, Scene, SystemStatus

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


def _iou(a, b) -> float:
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def merge_light_detections(dets: Sequence[Detection], zoom: Sequence[Detection]) -> List[Detection]:
    """Main detections plus traffic lights from the zoomed look that the main
    pass did not already find."""
    out = list(dets)
    lights = [d.box for d in dets if d.class_id == TRAFFIC_LIGHT_ID]
    for z in zoom:
        if all(_iou(z.box, b) < 0.3 for b in lights):
            out.append(z)
    return out


def zoom_region(frame_hw, ground: GroundModel):
    """(x0, y0, x1, y1) of the traffic light zoom: the middle half of the
    frame, above the horizon. None if it would be too small."""
    H, W = frame_hw
    hv = float(np.clip(ground.horizon_v(), 0.25 * H, 0.75 * H))
    x0, x1 = int(0.25 * W), int(0.75 * W)
    y0, y1 = int(max(0.0, hv - 0.45 * H)), int(min(float(H), hv + 0.05 * H))
    if x1 - x0 < 16 or y1 - y0 < 16:
        return None
    return x0, y0, x1, y1


def zoom_lights(detector: Detector, frame: np.ndarray, ground: GroundModel) -> List[Detection]:
    """Traffic lights found in an enlarged view of the zoom region, in
    full-frame pixels. The detector enlarges the crop to its input size, so
    small far-away lights become big enough."""
    region = zoom_region(frame.shape[:2], ground)
    if region is None:
        return []
    x0, y0, x1, y1 = region
    with T.sub("prep"):
        crop = np.ascontiguousarray(frame[y0:y1, x0:x1])
    found = detector.detect(crop)
    with T.sub("post"):
        return [Detection(box=(d.box[0] + x0, d.box[1] + y0, d.box[2] + x0, d.box[3] + y0),
                          score=d.score, class_id=d.class_id)
                for d in found if d.class_id == TRAFFIC_LIGHT_ID]


class Pipeline:
    def __init__(self, cfg: Config, camera: CameraModel, detector: Optional[Detector],
                 audio, pose_source: PoseSource, start_time: float,
                 depth: Optional[DepthPipeline] = None, ultrasonic: Optional[Ultrasonic] = None,
                 radar: Optional[Radar] = None, buttons: Optional[ButtonEvents] = None,
                 read_hw: bool = True, ground_in_background: bool = False):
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
        if self.patterns is not None and ground_in_background:
            # On the device the steps/zebra check runs beside the main loop. The
            # simulator and the tests run it inside step(), frame by frame.
            self.patterns = BackgroundGroundPatterns(self.patterns)
        self.monitors = Monitors(cfg.monitors, cfg.mount, start_time, read_hw=read_hw)
        self.engine = AlertEngine(cfg)
        self.frame_no = 0
        self.memory_level = 0          # highest level reached (see save_memory)
        self.dropped: List[str] = []   # features switched off to save memory or after an error
        self.last: Optional[StepResult] = None
        self.recent: List[Alert] = []
        self._dets: List[Detection] = []
        self._prev_us_t: Optional[float] = None        # newest ultrasonic reading at the last frame
        self._zoom_dets: List[Detection] = []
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
        depth map `depth_rel` instead of running the AI models.

        The `with T.stage(...)` marks time each stage for tools/time_pipeline.py;
        with the timer off (the default) they do nothing (soundvision/timing.py)."""
        T.begin_step()
        self.frame_no += 1
        with T.stage("pose"):
            pose = self.pose_source.get(now)
            self.ground.set_pose(pose)

        if frame is not None:
            with T.stage("monitors"):
                self.monitors.frame(now)
            if detections is not None:
                self._dets = list(detections)
            elif self.detector is not None and (self.frame_no - 1) % max(1, self.cfg.detector.every_n_frames) == 0:
                with T.group("detector"):
                    self._dets = self.detector.detect(frame)
            if (detections is None and self.detector is not None and self.cfg.modules.light_zoom
                    and (self.frame_no - 1) % max(1, self.cfg.modules.light_zoom_every) == 0):
                with T.group("zoom"):
                    self._zoom_dets = self._zoom_for_lights(frame)
        with T.stage("tracker"):
            dets = (merge_light_detections(self._dets, self._zoom_dets)
                    if frame is not None else [])
            tracks = self.tracker.update(dets, now, math.hypot(self.camera.width, self.camera.height))

        depth_res = None
        if self.depth is not None and frame is not None:
            try:
                with T.group("depth"):
                    depth_res = self.depth.process(frame, self.ground, dets, now, rel=depth_rel)
            except Exception as exc:
                log.warning("depth failed: %s", exc)

        with T.stage("sensors"):
            us_m, us_ok, us_t, us_earlier, us_close = None, False, None, [], False
            if self.ultrasonic is not None:
                us_t = self.ultrasonic.reading_time()
                us_ok = self.ultrasonic.is_working(now)
                us_close = self.ultrasonic.too_close(now)
                us_angle = pose.pitch_rad
                us_h = self.cfg.mount.camera_height_m
                us_m = self.ultrasonic.obstacle_distance(now, us_angle, us_h)
                # The sensor sends about 10 readings a second: below 10 fps more
                # than one comes between two frames. The ones before the newest
                # are used too, each at its own time (see SceneBuilder.build).
                us_earlier = [(t, self.ultrasonic.as_obstacle(m, us_angle, us_h))
                              for t, m in self.ultrasonic.readings_between(self._prev_us_t, us_t)]
                self._prev_us_t = us_t
            radar_obs = self.radar.obstacles(now) if self.radar is not None else []

        with T.stage("scene"):
            self.builder.frame = frame
            scene = self.builder.build(now, pose, tracks, depth_res, self.depth, us_m, us_ok, radar_obs,
                                       ultrasonic_t=us_t, ultrasonic_earlier=us_earlier,
                                       ultrasonic_too_close=us_close)

        events = []
        if frame is not None:
            # Extras: if one fails (even for lack of memory), switch it off and
            # carry on with the obstacle warnings.
            if self.lights is not None:
                try:
                    with T.stage("lights"):
                        ev = self.lights.update(tracks, frame, now)
                    if ev:
                        events.append(ev)
                except Exception as exc:
                    self._drop("traffic lights", exc)
            if self.patterns is not None:
                try:
                    with T.stage("patterns"):
                        mask = [t.det.box for t in tracks]
                        events.extend(self.patterns.update(frame, self.ground, mask, now))
                except Exception as exc:
                    self._drop("steps and zebra crossings", exc)

        with T.stage("monitors"):
            status = self.monitors.update(now, frame, pose)
        if status.memory_level > self.memory_level:
            self.save_memory(status.memory_level)
        with T.stage("alerts"):
            alerts, beep = self.engine.update(scene, status, events, now)

            for ev in self.buttons.drain():
                alerts.extend(self.engine.on_button(ev, scene, status, status.battery_pct, now))

        with T.stage("audio"):
            for a in alerts:
                self.audio.play(a)
                self._log(a, now)
            if beep is None:
                self.audio.set_beep(None)
            else:
                self.audio.set_beep(beep.interval_s, beep.pan)

        self.recent = (self.recent + alerts)[-10:]
        self.last = StepResult(scene, status, alerts, beep, tracks, depth_res, list(dets))
        T.end_step(now, frame is not None, len(dets))
        return self.last

    def save_memory(self, level: int) -> None:
        """Drop extras as free memory runs short, least important first, so the
        obstacle warnings (detector, tracker, ultrasonic, radar, alerts) are the
        last thing left. Levels only go up: a dropped feature stays off until
        SoundVision restarts. The monitors say "memory low, obstacle warnings
        only" from level 2."""
        if level <= self.memory_level:
            return
        self.memory_level = level
        if level >= 1:
            if self.cfg.modules.light_zoom:
                self.cfg.modules.light_zoom = False
                self._zoom_dets = []
                self.dropped.append("traffic light zoom")
            saver = getattr(self.audio, "save_memory", None)
            if saver is not None:
                saver(level)
        if level >= 2:
            if self.lights is not None:
                self.lights = None
                self.dropped.append("traffic lights")
            if self.patterns is not None:
                self._close_patterns()
                self.dropped.append("steps and zebra crossings")
            if self.depth is not None:
                try:
                    self.depth.close()
                except Exception:
                    pass
                self.depth = None
                self.dropped.append("depth model")
        if level >= 3:
            import gc
            gc.collect()
        log.warning("free memory short (level %d): switched off %s", level,
                    ", ".join(self.dropped) or "nothing yet")

    def _drop(self, name: str, exc: Exception) -> None:
        log.error("%s failed and is switched off: %s", name, exc)
        if name == "traffic lights":
            self.lights = None
        elif name == "steps and zebra crossings":
            self._close_patterns()
        self.dropped.append(name)

    def _close_patterns(self) -> None:
        closer = getattr(self.patterns, "close", None)
        if closer is not None:
            closer()
        self.patterns = None

    def _zoom_for_lights(self, frame: np.ndarray) -> List[Detection]:
        try:
            return zoom_lights(self.detector, frame, self.ground)
        except Exception as exc:
            log.warning("traffic light zoom failed: %s", exc)
            return []

    def say(self, alert: Alert, now: float) -> None:
        self.audio.play(alert)
        self._log(alert, now)

    def _log(self, alert: Alert, now: float) -> None:
        if self._alert_log is None:
            return
        import time as _t
        stamp = _t.strftime("%Y-%m-%d %H:%M:%S")
        try:
            self._alert_log.write(f"{stamp}\t{now:.2f}\t{alert.priority.name}\t{alert.text}\n")
            self._alert_log.flush()
        except (OSError, ValueError) as exc:
            # A full or failing SD card must not stop the warnings: without
            # this the error ended the main loop ("pipeline crashed") and the
            # restarted service crashed again at its first alert.
            log.warning("cannot write alert log (%s): alert log switched off", exc)
            log_file, self._alert_log = self._alert_log, None
            try:
                log_file.close()
            except (OSError, ValueError):
                pass

    def close(self) -> None:
        if self.patterns is not None:
            self._close_patterns()
        if self._alert_log is not None:
            try:
                self._alert_log.close()
            except (OSError, ValueError) as exc:
                log.warning("cannot close alert log: %s", exc)
            self._alert_log = None
