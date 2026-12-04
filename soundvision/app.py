"""Entry point: python -m soundvision [options]

  (no options)          run on the Raspberry Pi with all hardware
  --laptop              webcam + Ultralytics YOLO, no Pi hardware, debug window
  --video FILE          like --laptop but from a video file
  --sim NAME|all|list   scripted scenarios with simulated sensors (no hardware)
  --show                open the debug window
  --config FILE         settings file (default config.yaml)
"""
from __future__ import annotations

import argparse
import logging
import math
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import List, Optional

from .config import Config, laptop_overrides, load_config
from .geometry import CameraModel
from .types import Alert, Priority

log = logging.getLogger("soundvision")


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(prog="soundvision", description="SoundVision v1")
    p.add_argument("--config", default="config.yaml")
    p.add_argument("--laptop", action="store_true", help="webcam + Ultralytics, no Pi hardware")
    p.add_argument("--video", help="run on a video file instead of the camera")
    p.add_argument("--sim", help="run a simulated scenario (name, 'all' or 'list')")
    p.add_argument("--show", action="store_true", help="show the debug window")
    p.add_argument("--depth", choices=["geometry", "hailo"], help="distance mode")
    p.add_argument("--no-radar", action="store_true")
    p.add_argument("--quiet-log", action="store_true", help="only log warnings")
    return p.parse_args(argv)


def setup_logging(cfg: Config, quiet: bool) -> None:
    Path(cfg.system.log_dir).mkdir(parents=True, exist_ok=True)
    handlers = [logging.StreamHandler(sys.stdout)]
    try:
        handlers.append(logging.FileHandler(Path(cfg.system.log_dir) / "soundvision.log"))
    except OSError:
        pass
    logging.basicConfig(level=logging.WARNING if quiet else logging.INFO,
                        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
                        handlers=handlers)


# ---------------------------------------------------------------------------
# Live run (Pi or laptop)

def run_live(cfg: Config) -> int:
    from .audio import make_audio
    from .capture import make_camera
    from .depth import DepthPipeline, HailoDepthModel
    from .detector import make_detector
    from .pipeline import Pipeline
    from .sensors.buttons import KEY_EVENTS, ButtonEvents, GpioButtons
    from .sensors.imu import MPU6050, PoseSource
    from .sensors.radar import Radar
    from .sensors.ultrasonic import Ultrasonic
    from .watchdog import CrashMarker, Watchdog

    start = time.monotonic()
    watchdog = Watchdog(cfg.system.systemd_watchdog)
    marker = CrashMarker(cfg.system.log_dir)
    crashed_before = marker.previous_run_crashed()
    marker.set()

    audio = make_audio(cfg.audio).start()
    audio.tone("starting")

    started: list = []

    def try_start(name, factory):
        try:
            obj = factory()
            started.append(obj)
            return obj
        except Exception as exc:
            log.error("%s not available: %s", name, exc)
            return None

    camera_model = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg,
                               cfg.camera.calibration_file)
    imu = try_start("IMU", lambda: MPU6050(cfg.imu, cfg.mount).start()) if cfg.imu.enabled else None
    ultra = try_start("ultrasonic", lambda: Ultrasonic(cfg.ultrasonic).start()) if cfg.ultrasonic.enabled else None
    radar = try_start("radar", lambda: Radar(cfg.radar).start()) if cfg.radar.enabled else None
    events = ButtonEvents()
    if cfg.buttons.enabled:
        try_start("buttons", lambda: GpioButtons(cfg.buttons, events).start())

    from .detector import NullDetector
    from .capture import NoCamera

    problems: List[str] = []
    try:
        detector = make_detector(cfg.detector)
    except Exception as exc:
        log.error("detector not available: %s", exc)
        detector = NullDetector()
        problems.append("object detection not available")
    depth = None
    if cfg.depth.mode == "hailo":
        model = try_start("depth model", lambda: HailoDepthModel(cfg.depth))
        if model is not None:
            depth = DepthPipeline(cfg.depth, cfg.corridor, cfg.mount, model)

    try:
        camera = make_camera(cfg.camera).start()
    except Exception as exc:
        log.error("camera not available: %s", exc)
        camera = NoCamera()
    pipe = Pipeline(cfg, camera_model, detector, audio, PoseSource(cfg.mount, imu), start,
                    depth=depth, ultrasonic=ultra, radar=radar, buttons=events)

    stop = {"flag": False}

    def handle_signal(signum, frame):
        stop["flag"] = True

    signal.signal(signal.SIGTERM, handle_signal)
    signal.signal(signal.SIGINT, handle_signal)

    for words in problems:
        pipe.say(Alert(Priority.SYSTEM, "startup", [words], tone="system",
                       created=time.monotonic()), time.monotonic())
    first = True
    exit_code = 0
    try:
        while not stop["flag"]:
            frame, stamp = camera.latest(timeout=1.0)
            now = time.monotonic()
            if frame is None and camera.finished:
                break
            res = pipe.step(frame, now)
            watchdog.ping()
            if first and frame is not None:
                first = False
                audio.tone("ready", priority=Priority.SYSTEM)
                words = ["soundvision restarted"] if crashed_before else ["soundvision ready"]
                pipe.say(Alert(Priority.SYSTEM, "ready", words, created=now), now)
                watchdog.ready()
                log.info("ready (detector=%s, depth=%s, imu=%s, ultrasonic=%s, radar=%s)",
                         cfg.detector.backend, "on" if depth else "off", bool(imu), bool(ultra), bool(radar))
            if cfg.system.show_hud and frame is not None:
                if not _show_hud(cfg, pipe, frame, res, events, KEY_EVENTS):
                    break
            if pipe.engine.shutdown_requested:
                audio.wait_idle(3.0)
                if cfg.buttons.allow_shutdown:
                    subprocess.run(["sudo", "shutdown", "-h", "now"], check=False)
                break
    except Exception:
        log.exception("pipeline crashed")
        try:
            pipe.say(Alert(Priority.URGENT, "crash", ["system error", "restarting"],
                           tone="system", interrupt=True, created=time.monotonic()), time.monotonic())
            audio.wait_idle(3.0)
        except Exception:
            pass
        exit_code = 1
    finally:
        watchdog.stopping()
        camera.stop()
        for obj in started:
            try:
                obj.stop() if hasattr(obj, "stop") else obj.close()
            except Exception:
                pass
        if detector is not None:
            detector.close()
        pipe.close()
        audio.stop()
        if exit_code == 0:
            marker.clear()
        try:
            import cv2
            cv2.destroyAllWindows()
        except Exception:
            pass
    return exit_code


def _show_hud(cfg, pipe, frame, res, events, key_events) -> bool:
    import cv2
    from .hud import draw

    img = draw(frame, pipe.ground, res.tracks, res.scene, res.status, pipe.recent,
               cfg.corridor.half_width_m, depth_ok=bool(res.depth and res.depth.valid))
    cv2.imshow("SoundVision", img)
    key = cv2.waitKey(1) & 0xFF
    if key == ord("q"):
        return False
    if key in key_events:
        events.put(key_events[key])
    return True


# ---------------------------------------------------------------------------
# Simulation

def run_scenario(name: str, cfg: Optional[Config] = None, fps: Optional[float] = None,
                 echo: bool = True, show: bool = False, on_frame=None, seed: int = 1,
                 audio=None):
    """Run one scenario in virtual time. Returns (passed, RecordingAudio)."""
    from .audio import RecordingAudio
    from .pipeline import Pipeline
    from .sensors.imu import PoseSource
    from .sensors.radar import Radar
    from .sensors.ultrasonic import Ultrasonic
    from .sim import SimWorld, scenarios

    cfg = cfg or load_config(None)
    cfg.system.log_alerts = False
    sc = scenarios()[name]
    clock = {"t": 0.0}
    now_fn = lambda: clock["t"]  # noqa: E731

    camera = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    world = SimWorld(sc, cfg, camera, seed=seed)
    fps = fps or world.specs.process_fps
    audio = audio or RecordingAudio(echo=echo)
    ultra = Ultrasonic(cfg.ultrasonic, clock=now_fn) if cfg.ultrasonic.enabled else None
    radar = Radar(cfg.radar, clock=now_fn) if cfg.radar.enabled else None

    class SimPose(PoseSource):
        def get(self, now):
            return world.pose()

    pipe = Pipeline(cfg, camera, None, audio, SimPose(cfg.mount), 0.0,
                    ultrasonic=ultra, radar=radar, read_hw=False)
    if echo:
        print(f"\n=== {sc.name}: {sc.description}")
    dt = 1.0 / fps
    steps = int(sc.duration * fps)
    for _ in range(steps):
        world.step(dt)
        clock["t"] = world.t
        audio.set_time(world.t)
        pose = world.pose()
        frame = world.render(pose)
        if ultra is not None:
            ultra.push(world.ultrasonic(), t=world.t)
        if radar is not None:
            radar.push(world.radar_targets(), t=world.t)
        res = pipe.step(frame, world.t, detections=world.detections())
        if on_frame is not None:
            on_frame(world, pipe, frame, res, audio)
        if show:
            import cv2
            from .hud import draw
            img = draw(frame, pipe.ground, res.tracks, res.scene, res.status, pipe.recent,
                       cfg.corridor.half_width_m)
            cv2.imshow("SoundVision sim", img)
            if cv2.waitKey(int(dt * 1000)) & 0xFF == ord("q"):
                break
    heard = " | ".join(audio.texts()).lower()
    missing = [p for p in sc.expect if p.lower() not in heard]
    present = [p for p in sc.forbid if p.lower() in heard]
    # no phrase may be repeated within 3 seconds (audio spam)
    spoken = [(t, txt) for t, kind, txt in audio.events if kind in ("URGENT", "WARNING", "INFO", "SYSTEM")]
    repeats = sorted({b for (ta, a), (tb, b) in
                      ((x, y) for i, x in enumerate(spoken) for y in spoken[i + 1:])
                      if a == b and tb - ta < 3.0})
    if repeats:
        present.append(f"repeated: {repeats}")
    passed = not missing and not present
    if echo:
        verdict = "PASS" if passed else "FAIL"
        extra = []
        if missing:
            extra.append(f"missing {missing}")
        if present:
            extra.append(f"should not say {present}")
        print(f"--- {verdict} {sc.name} {'; '.join(extra)}")
    pipe.close()
    return passed, audio


def run_sim(arg: str, cfg: Config, show: bool) -> int:
    from .sim import scenarios

    names = list(scenarios())
    if arg == "list":
        for n, sc in scenarios().items():
            print(f"{n:22} {sc.description}")
        return 0
    chosen = names if arg == "all" else [arg]
    for n in chosen:
        if n not in names:
            print(f"unknown scenario {n!r}; use --sim list")
            return 2
    results = [run_scenario(n, cfg, show=show)[0] for n in chosen]
    print(f"\n{sum(results)}/{len(results)} scenarios passed")
    return 0 if all(results) else 1


def main(argv=None) -> int:
    args = parse_args(argv)
    overrides = {}
    if args.laptop or args.video:
        overrides = laptop_overrides()
        if args.video:
            overrides["camera"] = {"source": args.video}
    if args.sim:
        overrides = {"detector": {"backend": "sim"}, "imu": {"enabled": False},
                     "buttons": {"enabled": False}}
    if args.depth:
        overrides.setdefault("depth", {})["mode"] = args.depth
    if args.no_radar:
        overrides["radar"] = {"enabled": False}
    cfg = load_config(args.config, overrides)
    if args.show:
        cfg.system.show_hud = True
    setup_logging(cfg, args.quiet_log or bool(args.sim))
    if args.sim:
        return run_sim(args.sim, cfg, args.show)
    return run_live(cfg)
