"""Everything the device runs, started from the settings: camera, detector,
depth model, sensors, buttons, audio and the pipeline. Used by the main loop
(app.run_live), the soak test and the recorder.

With fake_sensors=True (laptop runs), sensors that are switched off are
replaced by stand-ins from fakes.py, so their code still runs.
"""
from __future__ import annotations

import logging
import time
from typing import List

from .config import Config
from .geometry import CameraModel

log = logging.getLogger(__name__)


class Live:
    def __init__(self, cfg: Config, fake_sensors: bool = False, detector=None, audio=None,
                 camera=None):
        from .audio import make_audio
        from .capture import NoCamera, make_camera
        from .depth import DepthPipeline, HailoDepthModel
        from .detector import NullDetector, make_detector
        from .pipeline import Pipeline
        from .sensors.buttons import ButtonEvents, GpioButtons
        from .sensors.imu import MPU6050, PoseSource
        from .sensors.radar import Radar
        from .sensors.ultrasonic import Ultrasonic

        self.cfg = cfg
        self.start = time.monotonic()
        self.started: list = []                  # things to stop at the end
        self.problems: List[str] = []            # said out loud at start-up
        self.audio = audio or make_audio(cfg.audio).start()
        self.audio.tone("starting")

        self.camera_model = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg,
                                        cfg.camera.calibration_file)
        self.imu = self._try("IMU", lambda: MPU6050(cfg.imu, cfg.mount).start()) if cfg.imu.enabled else None
        self.ultra = (self._try("ultrasonic", lambda: Ultrasonic(cfg.ultrasonic).start())
                      if cfg.ultrasonic.enabled else None)
        self.radar = self._try("radar", lambda: Radar(cfg.radar).start()) if cfg.radar.enabled else None
        if cfg.imu.enabled and self.imu is None and not fake_sensors:
            # distances come from the tilt: without the sensor they use the
            # configured mount angle and may be off
            self.problems.append("tilt sensor not working")
        if fake_sensors:
            from .fakes import FakeImu, FakeRadarStream, FakeUltrasonicStream
            if self.imu is None:
                self.imu = FakeImu(cfg.mount)
            if self.ultra is None:
                self.ultra = Ultrasonic(cfg.ultrasonic)
                self.started.append(FakeUltrasonicStream(self.ultra).start())
            if self.radar is None:
                self.radar = Radar(cfg.radar)
                self.started.append(FakeRadarStream(self.radar).start())
        self.events = ButtonEvents()
        if cfg.buttons.enabled:
            self._try("buttons", lambda: GpioButtons(cfg.buttons, self.events).start())

        if detector is None:
            try:
                detector = make_detector(cfg.detector)
            except Exception as exc:
                log.error("detector not available: %s", exc)
                detector = NullDetector()
                self.problems.append("object detection not available")
        self.detector = detector
        self.depth = None
        if cfg.depth.mode == "hailo":
            model = self._try("depth model", lambda: HailoDepthModel(cfg.depth))
            if model is not None:
                self.depth = DepthPipeline(cfg.depth, cfg.corridor, cfg.mount, model)
        try:
            # camera: a ready-made frame source (tools/time_pipeline.py --video)
            self.camera = (camera or make_camera(cfg.camera)).start()
        except Exception as exc:
            log.error("camera not available: %s", exc)
            self.camera = NoCamera()
        self.pose_source = PoseSource(cfg.mount, self.imu)
        self.pipe = Pipeline(cfg, self.camera_model, self.detector, self.audio, self.pose_source,
                             self.start, depth=self.depth, ultrasonic=self.ultra, radar=self.radar,
                             buttons=self.events, ground_in_background=True)

    def _try(self, name: str, factory):
        try:
            obj = factory()
            self.started.append(obj)
            return obj
        except Exception as exc:
            log.error("%s not available: %s", name, exc)
            return None

    def stop(self) -> None:
        self.camera.stop()
        for obj in self.started:
            try:
                obj.stop() if hasattr(obj, "stop") else obj.close()
            except Exception:
                pass
        if self.detector is not None:
            self.detector.close()
        self.pipe.close()
        self.audio.stop()
