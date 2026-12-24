"""One simulated run, step by step, with measurements for tuning.

Used by `python -m soundvision --sim`, the tests, the demo video tool and the
simulator app. The pipeline is the real one; only the inputs are simulated.
"""
from __future__ import annotations

import copy
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from .config import Config, load_config
from .geometry import CameraModel
from .sim import Scenario, SimSpecs, SimWorld


@dataclass
class Moment:
    t: float
    text: str
    true_distance: Optional[float]
    true_ttc: Optional[float]


@dataclass
class Metrics:
    first_warning: Optional[Moment] = None
    stops: List[Moment] = field(default_factory=list)
    min_distance: Optional[float] = None

    def summary(self) -> List[str]:
        out = []
        fw = self.first_warning
        if fw and fw.true_distance is not None:
            out.append(f"First warning at {fw.t:.1f} s, when it was really {fw.true_distance:.1f} m away.")
        for s in self.stops:
            if s.true_distance is not None:
                ttc = f", {s.true_ttc:.1f} s before reaching you" if s.true_ttc else ""
                out.append(f"'Stop' at {s.t:.1f} s, when it was really {s.true_distance:.1f} m away{ttc}.")
        if self.min_distance is not None:
            out.append(f"Closest approach: {self.min_distance:.2f} m.")
        return out


class SimSession:
    def __init__(self, scenario: Scenario, cfg: Optional[Config] = None,
                 specs: Optional[SimSpecs] = None, seed: int = 1, audio=None, echo: bool = False,
                 frame_detector=None):
        """frame_detector: run this detector on the rendered frames (so the
        traffic light zoom runs too) instead of reporting the drawn boxes."""
        from .audio import RecordingAudio
        from .depth import DepthPipeline
        from .pipeline import Pipeline
        from .sensors.imu import PoseSource
        from .sensors.radar import Radar
        from .sensors.ultrasonic import Ultrasonic

        self.cfg = cfg or load_config(None)
        self.cfg.system.log_alerts = False
        self.sc = copy.deepcopy(scenario)
        self.camera = CameraModel(self.cfg.camera.width, self.cfg.camera.height,
                                  self.cfg.camera.diag_fov_deg)
        self.world = SimWorld(self.sc, self.cfg, self.camera, seed=seed, specs=specs)
        self.fps = self.world.specs.process_fps
        self.dt = 1.0 / self.fps
        self.total_steps = int(round(self.sc.duration * self.fps))
        self.step_no = 0
        self._clock = {"t": 0.0}
        now_fn = lambda: self._clock["t"]  # noqa: E731
        self.audio = audio or RecordingAudio(echo=echo)
        c = self.cfg
        self.ultra = Ultrasonic(c.ultrasonic, clock=now_fn) if c.ultrasonic.enabled else None
        self.radar = Radar(c.radar, clock=now_fn) if c.radar.enabled else None
        self.depth = (DepthPipeline(c.depth, c.corridor, c.mount)
                      if c.depth.mode == "hailo" else None)
        world = self.world

        class SimPose(PoseSource):
            def get(self, now):
                return world.pose()

        self.frame_detector = frame_detector
        self.pipe = Pipeline(c, self.camera, frame_detector, self.audio, SimPose(c.mount), 0.0,
                             depth=self.depth, ultrasonic=self.ultra, radar=self.radar,
                             read_hw=False)
        self.metrics = Metrics()
        self._d_in: Optional[float] = None
        self.frame = None
        self.result = None

    @property
    def done(self) -> bool:
        return self.step_no >= self.total_steps

    def step(self):
        w = self.world
        w.step(self.dt)
        self.step_no += 1
        self._clock["t"] = w.t
        self.audio.set_time(w.t)
        pose = w.pose()
        frame = w.render(pose)
        # Every reading the sensors sent since the last frame, each at its own
        # time (about 10 a second): below 10 fps more than one per frame.
        if self.ultra is not None:
            for t, m in w.ultrasonic_readings():
                self.ultra.push(m, t=t)
        if self.radar is not None:
            for t, targets in w.radar_reports():
                self.radar.push(targets, t=t)
        rel = w.depth_map() if self.depth is not None else None
        dets = None if self.frame_detector is not None else w.detections()
        res = self.pipe.step(frame, w.t, detections=dets, depth_rel=rel)
        self._measure(res)
        self.frame, self.result = frame, res
        return frame, res

    def run(self, on_frame=None) -> "SimSession":
        while not self.done:
            frame, res = self.step()
            if on_frame is not None:
                on_frame(self.world, self.pipe, frame, res, self.audio)
        return self

    # -- measurements against the simulated truth -------------------------------
    def _truth(self) -> Tuple[Optional[float], Optional[float]]:
        """Distance and time to reach the nearest real thing in the walking path."""
        w = self.world
        hw = self.cfg.corridor.half_width_m
        best = None
        for o in w.sc.objects:
            if not w._active(o) or abs(o.lateral) - o.width / 2 > hw + 0.1:
                continue
            if o.bottom > self.cfg.mount.user_height_m + 0.2:
                continue
            closing = w.sc.user_speed - o.v_forward
            if best is None or o.forward < best[0]:
                best = (o.forward, closing)
        if best is None:
            return None, None
        d, closing = best
        return d, (d / closing if closing > 0.05 else None)

    def _measure(self, res) -> None:
        d, ttc = self._truth()
        if (self.sc.steps_in_at is not None and self._d_in is None
                and self.world.t >= self.sc.steps_in_at - 1e-9 and d is not None):
            # how far ahead it was when it stepped into the path (this frame
            # can be a little later)
            self._d_in = d + self._closing() * (self.world.t - self.sc.steps_in_at)
        if d is not None:
            m = self.metrics
            m.min_distance = d if m.min_distance is None else min(m.min_distance, d)
        for a in res.alerts:
            if a.key.startswith("warn:") and self.metrics.first_warning is None:
                self.metrics.first_warning = Moment(self.world.t, a.text, d, ttc)
            if a.priority.name == "URGENT":
                self.metrics.stops.append(Moment(self.world.t, a.text, d, ttc))

    # -- verdict -------------------------------------------------------------------
    def verdict(self) -> Tuple[bool, List[str], List[str]]:
        events = self.audio.events
        heard = " | ".join(e[2] for e in events).lower()
        expect = list(self.sc.expect) + (list(self.sc.expect_depth) if self.depth else [])
        missing = [p for p in expect if p.lower() not in heard]
        present = [p for p in self.sc.forbid if p.lower() in heard]
        spoken = [(t, txt) for t, kind, txt in events if kind in ("URGENT", "WARNING", "INFO", "SYSTEM")]
        repeats = sorted({b for i, (ta, a) in enumerate(spoken) for tb, b in spoken[i + 1:]
                          if a == b and tb - ta < 3.0})
        if repeats:
            present.append(f"repeated within 3 s: {repeats}")
        if self.sc.stop_in_time:
            late = self.stop_lateness()
            if late is not None and late > 0.0:
                missing.append(f"\"stop\" in time ({late:.2f} m late)")
        return (not missing and not present), missing, present

    def _closing(self) -> float:
        """The scenario's closing speed: the user's plus the fastest object's toward them."""
        return self.sc.user_speed - min((o.v_forward for o in self.sc.objects), default=0.0)

    def stop_deadline(self) -> Tuple[float, float]:
        """The distance by which the device's own rule says "stop" (alerts.urgent_*)
        for this scenario's closing speed, and the allowance for the rule being
        checked once per processed frame (one frame of closing, plus 2 cm of
        sensor accuracy)."""
        a = self.cfg.alerts
        closing = self._closing()
        if closing >= a.urgent_moving_mps:
            need = closing * a.urgent_ttc_s
        else:
            need = min(a.urgent_distance_m, closing * a.urgent_ttc_s)
        if self.sc.steps_in_at is not None and self._d_in is not None:
            # Something that steps into the path suddenly can't get "stop"
            # before the camera can measure its closing speed: a frame of
            # detection delay, a second detection to make it a track and three
            # distances for a speed (perception.camera_obstacles).
            reaction = (self.world.specs.detect_latency_frames + 3) / self.fps
            need = min(need, self._d_in - closing * reaction)
        return need, closing / self.fps + 0.02

    def stop_lateness(self) -> Optional[float]:
        """How many metres too close the first "stop" came (<= 0: in time); None
        if there was no "stop"."""
        st = [m for m in self.metrics.stops if m.true_distance is not None]
        if not st:
            return None
        need, allowance = self.stop_deadline()
        return need - allowance - st[0].true_distance

    def close(self) -> None:
        self.pipe.close()
