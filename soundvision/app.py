"""Entry point: python -m soundvision [options]

  (no options)          run on the Raspberry Pi with all hardware
  --laptop              webcam + Ultralytics YOLO, no Pi hardware, debug window
  --video FILE          like --laptop but from a video file
  --sim NAME|all|list   scripted scenarios with simulated sensors (no hardware)
  --fps N               with --sim: process N frames a second (default 15), e.g. the
                        speed tools/time_pipeline.py measured on the Pi
  --show                open the debug window
  --record              also record a small video + sensor readings (off by default;
                        recordings show people: delete them once checked)
  --replay FOLDER       run the pipeline again on a recording (on a laptop)
  --config FILE         settings file (default config.yaml)
"""
from __future__ import annotations

import argparse
import copy
import logging
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Optional

from .config import Config, laptop_overrides, load_config
from .timing import TIMER as T
from .types import Alert, Priority

log = logging.getLogger("soundvision")


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(prog="soundvision", description="SoundVision v1")
    p.add_argument("--config", default="config.yaml")
    p.add_argument("--laptop", action="store_true", help="webcam + Ultralytics, no Pi hardware")
    p.add_argument("--video", help="run on a video file instead of the camera")
    p.add_argument("--sim", help="run a simulated scenario (name, 'all' or 'list')")
    p.add_argument("--show", action="store_true", help="show the debug window")
    p.add_argument("--fps", type=float,
                   help="simulator: frames processed per second (default 15); use the speed "
                        "measured on the Pi (tools/time_pipeline.py)")
    p.add_argument("--camera", choices=["clean", "messy"], default="clean",
                   help="simulator: the camera's boxes, clean (default) or messy like the real Pi's "
                        "(they jump in size, flicker and merge; soundvision/sim.py, MESSY_CAMERA)")
    p.add_argument("--seed", type=int, default=1, help="simulator: random seed (default 1)")
    p.add_argument("--depth", choices=["geometry", "hailo"], help="distance mode")
    p.add_argument("--no-radar", action="store_true")
    p.add_argument("--quiet-log", action="store_true", help="only log warnings")
    p.add_argument("--verbose", action="store_true", help="also show libcamera's INFO and WARN lines")
    p.add_argument("--record", action="store_true",
                   help="record video and sensor readings to record.dir (see soundvision/recording.py)")
    p.add_argument("--replay", metavar="FOLDER", help="run the pipeline on a recording")
    p.add_argument("--detector", action="store_true",
                   help="replay: run the detector on the video instead of using the recorded boxes")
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

def run_live(cfg: Config, hooks=(), max_seconds: Optional[float] = None,
             fake_sensors: bool = False, detector=None, audio=None, camera=None) -> int:
    """The device's main loop (soundvision/live.py builds the parts).

    hooks: objects with on_start(live), on_step(live, frame, res, now) and
    on_stop(live), used by the soak test and the recorder. max_seconds stops
    the loop after that long (soak test). fake_sensors: stand-ins for sensors
    that are switched off (laptop runs). A hook whose `done` becomes true also
    ends the loop (tools/time_pipeline.py). camera: a frame source to use
    instead of the configured camera."""
    from .live import Live
    from .sensors.buttons import KEY_EVENTS
    from .watchdog import CrashMarker, Watchdog, restart_words

    watchdog = Watchdog(cfg.system.systemd_watchdog)
    marker = CrashMarker(cfg.system.log_dir)
    start_words = restart_words(marker.previous_run_crashed())

    stop = {"flag": False}

    def handle_signal(signum, frame):
        stop["flag"] = True

    # Before anything slow: a stop (SIGTERM) or Ctrl+C while the models load
    # must end the run cleanly, not kill it with the crash marker left behind.
    try:
        signal.signal(signal.SIGTERM, handle_signal)
        signal.signal(signal.SIGINT, handle_signal)
    except ValueError:
        pass                                    # not the main thread (tests)
    marker.set()
    try:
        live = Live(cfg, fake_sensors=fake_sensors, detector=detector, audio=audio, camera=camera)
    except (KeyboardInterrupt, SystemExit):
        marker.clear()                          # stopped while starting: not a crash
        raise
    pipe, audio, camera = live.pipe, live.audio, live.camera

    for words in live.problems:
        # each its own key: alerts with the same key replace each other in the queue
        pipe.say(Alert(Priority.SYSTEM, "startup:" + words, [words], tone="system",
                       created=time.monotonic()), time.monotonic())
    for h in hooks:
        h.on_start(live)
    first = True
    exit_code = 0
    end = None if max_seconds is None else live.start + max_seconds
    try:
        while not stop["flag"]:
            if T.on:
                t_wait = time.perf_counter()
            frame, stamp = camera.latest(timeout=1.0)
            now = time.monotonic()
            if T.on:                              # tools/time_pipeline.py
                T.camera(time.perf_counter() - t_wait, now - stamp if frame is not None else None)
            if frame is None and camera.finished:
                break
            if end is not None and now >= end:
                break
            res = pipe.step(frame, now)
            for h in hooks:
                h.on_step(live, frame, res, now)
            if any(getattr(h, "done", False) for h in hooks):
                break
            watchdog.ping()
            if first and frame is not None:
                first = False
                audio.tone("ready", priority=Priority.SYSTEM)
                words = start_words
                pipe.say(Alert(Priority.SYSTEM, "ready", words, created=now), now)
                watchdog.ready()
                log.info("ready (detector=%s, depth=%s, imu=%s, ultrasonic=%s, radar=%s)",
                         cfg.detector.backend, "on" if live.depth else "off", bool(live.imu),
                         bool(live.ultra), bool(live.radar))
                from .monitors import read_mem_available_mb
                mem = read_mem_available_mb()
                if mem is not None:
                    log.info("free memory after start-up: %.0f MB", mem)
            if cfg.system.show_hud and frame is not None:
                if not _show_hud(cfg, pipe, frame, res, live.events, KEY_EVENTS):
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
        try:
            watchdog.stopping()
            for h in hooks:
                try:
                    h.on_stop(live)
                except Exception:
                    log.exception("hook failed while stopping")
            live.stop()
        finally:
            if exit_code == 0:
                marker.clear()                  # even if stopping the parts failed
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
                 audio=None, specs=None, camera: str = "clean"):
    """Run one scenario in virtual time. Returns (passed, audio record).
    camera: "clean" or "messy" (SimSpecs.with_camera)."""
    from .sim import SimSpecs, scenarios
    from .simsession import SimSession

    cfg = cfg or load_config(None)
    sc = copy.deepcopy(scenarios()[name])
    sc.pitch_deg = cfg.mount.nominal_pitch_deg     # worn at the casing's tilt
    if fps or camera != "clean":
        specs = (specs or SimSpecs.from_config(cfg)).with_camera(camera)
        if fps:
            specs.process_fps = fps
    session = SimSession(sc, cfg, specs=specs, seed=seed, audio=audio, echo=echo)
    if echo:
        print(f"\n=== {sc.name}: {sc.description}")

    def each(world, pipe, frame, res, aud):
        if on_frame is not None:
            on_frame(world, pipe, frame, res, aud)
        if show:
            import cv2
            from .hud import draw
            img = draw(frame, pipe.ground, res.tracks, res.scene, res.status, pipe.recent,
                       session.cfg.corridor.half_width_m)
            cv2.imshow("SoundVision sim", img)
            cv2.waitKey(int(session.dt * 1000))

    session.run(each)
    passed, missing, present = session.verdict()
    if echo:
        extra = []
        if missing:
            extra.append(f"missing {missing}")
        if present:
            extra.append(f"should not say {present}")
        print(f"--- {'PASS' if passed else 'FAIL'} {sc.name} {'; '.join(extra)}")
        for line in session.metrics.summary():
            print(f"    {line}")
    session.close()
    return passed, session.audio


def run_sim(arg: str, cfg: Config, show: bool, fps: Optional[float] = None,
            camera: str = "clean", seed: int = 1) -> int:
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
    if fps:
        print(f"Simulating {fps:g} processed frames a second")
    if camera != "clean":
        print(f"Simulating a {camera} camera")
    if seed != 1:
        print(f"Random seed {seed}")
    results = [run_scenario(n, cfg, fps=fps, show=show, camera=camera, seed=seed)[0] for n in chosen]
    print(f"\n{sum(results)}/{len(results)} scenarios passed")
    return 0 if all(results) else 1


def main(argv=None) -> int:
    args = parse_args(argv)
    overrides = {}
    if args.laptop or args.video:
        # a video is read upright at its own size (it used to be turned on its side)
        overrides = laptop_overrides(args.video)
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
    from .capture import set_libcamera_verbose
    set_libcamera_verbose(args.verbose)
    if args.sim:
        return run_sim(args.sim, cfg, args.show, args.fps, camera=args.camera, seed=args.seed)
    if args.replay:
        return run_replay(args.replay, cfg, args.detector)
    hooks = []
    if args.record:
        from .recording import Recorder
        hooks.append(Recorder(cfg))
    return run_live(cfg, hooks=hooks)


def run_replay(folder: str, cfg: Config, use_detector: bool = False) -> int:
    """Print what is said on the recording now, next to what was said then,
    and check expect.yaml if the folder has one."""
    from .recording import Replay, load_expect
    detector = None
    if use_detector:
        from .detector import make_detector
        detector = make_detector(cfg.detector)
    rp = Replay(folder, cfg, detector=detector).run()
    rp.close()
    now = [(t, f"{k:7s} {txt}") for t, k, txt in rp.spoken()]
    then = [(t, f"{k:7s} {txt}") for t, k, txt in rp.recorded_alerts]
    print(f"Replay of {folder}: {len(rp.steps)} steps, "
          f"{float(rp.steps[-1]['time_s']) - float(rp.steps[0]['time_s']):.1f} s" if rp.steps else "no steps")
    print(f"  {'time':>7}  {'said on the walk':40s}  said now")
    for t in sorted({round(t, 1) for t, _ in now + then}):
        a = [x for tt, x in then if round(tt, 1) == t]
        b = [x for tt, x in now if round(tt, 1) == t]
        for i in range(max(len(a), len(b))):
            print(f"  {t:7.1f}  {(a[i] if i < len(a) else ''):40s}  {b[i] if i < len(b) else ''}")
    expect = load_expect(folder)
    if expect is None:
        return 0
    ok, missing, present = rp.check(expect)
    print("PASS" if ok else f"FAIL  missing {missing}  said but should not be {present}")
    return 0 if ok else 1
