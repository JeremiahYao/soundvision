#!/usr/bin/env python3
"""Check each part of the SoundVision hardware on its own.

    python tools/check_hardware.py all          quick check of everything
    python tools/check_hardware.py system       free memory and SD card space
    python tools/check_hardware.py camera       grab frames, report fps and field of view
    python tools/check_hardware.py hailo        list the AI HAT+ models and time them
    python tools/check_hardware.py imu          live pitch/roll (for imu.axes and offsets)
    python tools/check_hardware.py ultrasonic   live distance readings
    python tools/check_hardware.py radar        live rear targets
    python tools/check_hardware.py buttons      press the buttons
    python tools/check_hardware.py audio        tones and a spoken sentence, left then right
    python tools/check_hardware.py soak 15      15 minutes of the full pipeline: memory, power, heat, fps
    python tools/check_hardware.py lights 30    30 s of traffic light detection, zoom off vs on
    python tools/check_hardware.py distance     lines on the floor at 1-5 m (distance_check.jpg)
    python tools/check_hardware.py radar 120 --log radar.csv   log every rear target

Options:
    --laptop        no Pi: webcam (or --video FILE) and fake sensors
    --video FILE    read camera frames from a video file
    --config FILE   settings file (default config.yaml)
    --log FILE      radar: write every target to this CSV (see tools/radar_report.py)
    --verbose       also show libcamera's INFO and WARN lines
"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from soundvision.config import laptop_overrides, load_config  # noqa: E402

cfg = load_config("config.yaml")
LAPTOP = False        # set by --laptop / --video: fake sensors instead of the Pi's


def ok(msg):
    print(f"  OK    {msg}")


def bad(msg):
    print(f"  FAIL  {msg}")


def check_camera(seconds: float = 3.0) -> bool:
    print("Camera")
    from soundvision.capture import make_camera
    from soundvision.geometry import CameraModel
    try:
        cam = make_camera(cfg.camera).start()
    except Exception as exc:
        bad(f"cannot start camera: {exc}")
        return False
    n, t0, frame = 0, time.monotonic(), None
    while time.monotonic() - t0 < seconds:
        f, _ = cam.latest(1.0)
        if f is not None:
            frame, n = f, n + 1
    cam.stop()
    if frame is None:
        bad("no frames")
        return False
    model = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg,
                        cfg.camera.calibration_file)
    ok(f"{n / seconds:.1f} fps, {frame.shape[1]}x{frame.shape[0]}, mean brightness {frame.mean():.0f}")
    ok(f"field of view used: {math.degrees(model.hfov_rad):.0f} x {math.degrees(model.vfov_rad):.0f} deg"
       f"{' (calibrated)' if model.dist is not None else ' (from diag_fov_deg)'}")
    try:
        import cv2
        cv2.imwrite("camera_test.jpg", frame)
        ok("saved camera_test.jpg (delete it afterwards)")
        if cfg.camera.rotate_deg % 360 in (90, 270):
            other = 270 if cfg.camera.rotate_deg % 360 == 90 else 90
            print(f"  Open it: the sky must be at the top. If it's upside down, set\n"
                  f"  camera: rotate_deg: {other} in config.yaml.")
    except Exception:
        pass
    return True


def check_hailo() -> bool:
    print("AI HAT+ (Hailo)")
    import numpy as np
    try:
        from soundvision.hailo_runtime import HailoModel
    except Exception as exc:
        bad(f"HailoRT not installed: {exc} (sudo apt install hailo-all)")
        return False
    good = True
    for path in [cfg.detector.hef_path] + ([cfg.depth.hef_path] if cfg.depth.mode == "hailo" else []):
        if not Path(path).exists():
            bad(f"{path} not found (see README, Models)")
            good = False
            continue
        try:
            m = HailoModel(path)
            print(m.describe())
            img = np.zeros(m.input_shape, np.uint8)
            m.infer(img)
            t0 = time.monotonic()
            for _ in range(20):
                m.infer(img)
            dt = (time.monotonic() - t0) / 20
            ok(f"{Path(path).name}: {dt * 1000:.1f} ms per frame ({1 / dt:.0f} fps)")
            if path == cfg.detector.hef_path and len(m.output_names) != 1:
                bad("detector HEF must have NMS built in (one output)")
                good = False
            m.close()
        except Exception as exc:
            bad(f"{path}: {exc}")
            good = False
    return good


def check_imu(seconds: float = 0.0) -> bool:
    print("Tilt sensor (MPU-6050)")
    from soundvision.sensors.imu import MPU6050
    try:
        imu = MPU6050(cfg.imu, cfg.mount).start()
    except Exception as exc:
        bad(f"{exc} (enable I2C with raspi-config; check wiring; i2cdetect -y 1 should show 68)")
        return False
    time.sleep(0.5)
    if seconds <= 0:
        p = imu.pose(time.monotonic())
        imu.stop()
        if p is None:
            bad("no readings")
            return False
        ok(f"pitch {math.degrees(p.pitch_rad):.1f} deg, roll {math.degrees(p.roll_rad):.1f} deg")
        return True
    print("  Tilt the device NOSE DOWN: pitch should go UP.")
    print("  Lower its RIGHT side: roll should go UP. If not, change imu.axes in config.yaml.")
    print("  Then wear it, stand straight, and set mount.imu_pitch_offset_deg so pitch")
    print("  equals the camera's real downward tilt. Ctrl+C to stop.")
    try:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            p = imu.pose(time.monotonic())
            if p:
                print(f"\r  pitch {math.degrees(p.pitch_rad):6.1f}   roll {math.degrees(p.roll_rad):6.1f}   ",
                      end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    print()
    imu.stop()
    return True


def check_ultrasonic(seconds: float = 2.0) -> bool:
    print("Ultrasonic (A02YYUW)")
    from soundvision.sensors.ultrasonic import Ultrasonic
    try:
        us = Ultrasonic(cfg.ultrasonic).start()
    except Exception as exc:
        bad(f"{exc} (enable the UART; see README wiring)")
        return False
    try:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            hist = us.history()
            last = f"{hist[-1][1]:.2f} m" if hist else "no reading"
            print(f"\r  {last}   ({len(hist)} readings)   ", end="", flush=True)
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    print()
    n = len(us.history())
    us.stop()
    if n == 0:
        bad("no readings: check TX->RX wiring and the port name")
        return False
    ok("readings arriving")
    return True


def check_radar(seconds: float = 2.0, log_path: str = "", fake: bool = False) -> bool:
    print("Rear radar (HLK-LD2450)" + (" - FAKE: someone walking 0.5-8 m behind" if fake else ""))
    from soundvision.sensors.radar import Radar
    stream = None
    try:
        if fake:
            from soundvision.fakes import FakeRadarStream
            r = Radar(cfg.radar)
            stream = FakeRadarStream(r).start()
        else:
            r = Radar(cfg.radar).start()
    except Exception as exc:
        bad(f"{exc} (enable the second UART; see README wiring)")
        return False
    logger = None
    if log_path:
        from soundvision.radarlog import RadarLogger
        logger = RadarLogger(log_path, t0=time.monotonic())
        r.listeners.append(logger)
        print(f"  logging every target to {log_path} (then: python tools/radar_report.py {log_path})")
    try:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            now = time.monotonic()
            obs = r.obstacles(now)
            txt = ", ".join(f"{-o.forward_m:.1f} m closing {o.closing_mps:+.1f} m/s" for o in obs) or "none"
            print(f"\r  frames: {'yes' if r.is_working(now) else 'no '}  targets: {txt}      ",
                  end="", flush=True)
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    print()
    working = r.is_working(time.monotonic())
    if stream is not None:
        stream.stop()
    r.stop()
    if logger is not None:
        logger.close()
        from soundvision.radarlog import analyse, read_log
        for line in analyse(read_log(log_path)).lines():
            print("  " + line)
    (ok if working else bad)("frames arriving" if working else "no frames: check wiring, port, 256000 baud")
    return working


def check_buttons(seconds: float = 15.0) -> bool:
    print("Buttons: press round (ahead), hold it, press square (mode)...")
    from soundvision.sensors.buttons import ButtonEvents, GpioButtons
    ev = ButtonEvents()
    try:
        b = GpioButtons(cfg.buttons, ev).start()
    except Exception as exc:
        bad(str(exc))
        return False
    seen = set()
    end = time.monotonic() + seconds
    while time.monotonic() < end and len(seen) < 3:
        for e in ev.drain():
            print(f"  got {e}")
            seen.add(e)
        time.sleep(0.05)
    b.stop()
    (ok if seen else bad)(f"events: {sorted(seen) or 'none'}")
    return bool(seen)


def check_audio() -> bool:
    print("Audio")
    from soundvision.audio import make_audio
    from soundvision.types import Alert, Priority
    audio = make_audio(cfg.audio).start()
    print(f"  speech engine: {getattr(audio.speech.backend, 'name', 'none (text only)')}")
    for pan, words in ((-1.0, ["obstacle", "ahead left"]), (1.0, ["obstacle", "ahead right"])):
        audio.play(Alert(Priority.WARNING, f"test{pan}", words, tone="info", pan=pan,
                         created=time.monotonic()))
        audio.wait_idle(8.0)
        time.sleep(0.3)
    audio.play(Alert(Priority.URGENT, "u", ["stop"], tone="urgent", created=time.monotonic()))
    audio.wait_idle(5.0)
    audio.stop()
    ok("you should have heard: left, right, then the urgent tone and 'stop'")
    return True


def check_system() -> bool:
    print("System (memory and storage)")
    import shutil
    from soundvision.monitors import read_mem_available_mb
    total = None
    try:
        with open("/proc/meminfo") as f:
            total = int(f.readline().split()[1]) / 1024.0
    except (OSError, ValueError, IndexError):
        pass
    free = read_mem_available_mb()
    good = True
    if total is None or free is None:
        bad("could not read /proc/meminfo")
        good = False
    else:
        (ok if free >= 300 else bad)(f"RAM {total:.0f} MB, {free:.0f} MB free before SoundVision starts "
                                    "(want 300+ on the 1 GB Pi: use Raspberry Pi OS Lite, no desktop)")
        good = free >= 300
    try:
        with open("/proc/swaps") as f:
            zram = any(line.startswith("/dev/zram") for line in f)
        (ok if zram else bad)("compressed memory (zram) " + ("on" if zram else "off: run deploy/install.sh"))
    except OSError:
        pass
    disk = shutil.disk_usage("/")
    gb = disk.free / 1e9
    (ok if gb >= 4 else bad)(f"SD card: {gb:.1f} GB free of {disk.total / 1e9:.0f} GB")
    for line in power_supply_lines():
        print(line)
    dev_lines, dev_ok = device_lines(cfg)
    for line in dev_lines:
        print(line)
    return good and gb >= 4 and dev_ok


def device_lines(c, exists=None, cmdline_path: str = "/proc/cmdline",
                 model_path: str = "/proc/device-tree/model", realpath=None):
    """The device files the sensors need, and no serial console on their
    pins. Returns (lines, all fine). Skipped when not on a Raspberry Pi."""
    import os
    exists = exists or os.path.exists
    realpath = realpath or os.path.realpath
    try:
        model = Path(model_path).read_text(errors="ignore")
    except OSError:
        model = ""
    if "Raspberry Pi" not in model:
        return ["  n/a   I2C and UART device files (not a Raspberry Pi)"], True
    install = "bash deploy/install.sh, then sudo reboot"
    parts = [
        ("/dev/i2c-1", "I2C bus for the tilt sensor (GPIO 2/3)",
         f"sudo modprobe i2c-dev now; for every boot: {install}"),
        (c.ultrasonic.port, "UART for the ultrasonic sensor (GPIO 14/15)",
         f"needs dtparam=uart0=on in /boot/firmware/config.txt: {install}"),
        (c.radar.port, "UART for the radar (GPIO 4/5)",
         f"needs dtoverlay=uart2-pi5 in /boot/firmware/config.txt: {install}"),
    ]
    lines, good = [], True
    for path, what, fix in parts:
        if exists(path):
            lines.append(f"  OK    {path}: {what}")
        else:
            lines.append(f"  FAIL  {path} missing: {what}. Fix: {fix}")
            good = False
    try:
        cmdline = Path(cmdline_path).read_text()
    except OSError:
        cmdline = ""
    consoles = [w.split("=", 1)[1].split(",")[0] for w in cmdline.split() if w.startswith("console=")]
    on_pins = {realpath(f"/dev/{name}") for name in consoles}
    used = [p for p in (c.ultrasonic.port, c.radar.port) if realpath(p) in on_pins]
    if used:
        lines.append(f"  FAIL  a serial console uses {', '.join(used)}, the sensors' pins. Fix: {install} "
                     "(it removes console=ttyAMA0/ttyAMA2 from /boot/firmware/cmdline.txt)")
        good = False
    else:
        lines.append("  OK    no serial console on the sensors' UARTs")
    return lines, good


def power_supply_lines(root: str = "/proc/device-tree/chosen/power") -> list:
    """What the Pi 5 negotiated with the power supply (Raspberry Pi documentation,
    'Power supplies and Raspberry Pi OS'). On a power bank that can't offer
    5 V 5 A the Pi limits all USB devices together to 600 mA."""
    from soundvision.monitors import read_throttled

    def read_be(name):
        try:
            data = (Path(root) / name).read_bytes()
            return int.from_bytes(data[:4], "big")
        except (OSError, ValueError):
            return None
    out = []
    current = read_be("max_current")
    high = read_be("usb_max_current_enable")
    if current is None:
        out.append("  n/a   power supply details (not a Pi 5)")
    else:
        out.append(f"  info  power supply offers {current / 1000:.1f} A at 5 V")
        if high:
            out.append("  info  USB ports may draw 1.6 A in total")
        else:
            out.append("  info  USB ports limited to 600 mA in total (normal on a power bank: the USB "
                       "sound card needs about 100 mA)")
    thr = read_throttled()
    if thr is not None:
        (bad if thr & 0x10000 else ok)("under-voltage since boot" if thr & 0x10000 else
                                       "no under-voltage since boot")
    return out


def _camera():
    from soundvision.capture import make_camera
    return make_camera(cfg.camera).start()


def _pose_now(seconds: float = 1.0):
    """Average tilt over `seconds` from the IMU (fake on a laptop), else the nominal tilt."""
    from soundvision.sensors.imu import MPU6050, PoseSource
    from soundvision.types import Pose
    imu = None
    try:
        if LAPTOP or not cfg.imu.enabled:
            from soundvision.fakes import FakeImu
            imu = FakeImu(cfg.mount, bounce_deg=0.0)
        else:
            imu = MPU6050(cfg.imu, cfg.mount).start()
    except Exception as exc:
        bad(f"tilt sensor not working ({exc}); using the nominal {cfg.mount.nominal_pitch_deg:g} deg")
    src = PoseSource(cfg.mount, imu)
    pitches, rolls = [], []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        p = src.get(time.monotonic())
        pitches.append(p.pitch_rad)
        rolls.append(p.roll_rad)
        time.sleep(0.05)
    if imu is not None and hasattr(imu, "stop"):
        imu.stop()
    return Pose(sum(pitches) / len(pitches), sum(rolls) / len(rolls), from_imu=imu is not None)


def check_distance(frame=None, pose=None, out: str = "distance_check.jpg") -> bool:
    print("Distance lines (stand straight on flat floor, tape at 1-5 m)")
    import cv2
    from soundvision.distancecheck import advice, draw
    from soundvision.geometry import CameraModel, GroundModel
    if pose is None:
        pose = _pose_now()
    if frame is None:
        try:
            cam = _camera()
        except Exception as exc:
            bad(f"cannot start camera: {exc}")
            return False
        frame = None
        for _ in range(10):                       # let the exposure settle
            f, _ = cam.latest(1.0)
            frame = f if f is not None else frame
        cam.stop()
        if frame is None:
            bad("no frames")
            return False
    model = CameraModel(frame.shape[1], frame.shape[0], cfg.camera.diag_fov_deg, cfg.camera.calibration_file)
    ground = GroundModel(model, cfg.mount.camera_height_m)
    ground.set_pose(pose)
    pitch = math.degrees(pose.pitch_rad)
    if not (cfg.mount.pitch_min_deg <= pitch <= cfg.mount.pitch_max_deg):
        bad(f"tilt {pitch:.1f} deg is outside {cfg.mount.pitch_min_deg:g}-{cfg.mount.pitch_max_deg:g} deg: "
            "fix the mount first")
    cv2.imwrite(out, draw(frame, ground))
    ok(f"saved {out}: the yellow lines should sit on the tape (delete it afterwards)")
    for line in advice(ground, cfg.mount.camera_height_m, pitch):
        print("  " + line)
    return True


def check_lights(seconds: float = 30.0, detector=None, camera=None, pose=None,
                 out: str = "light_zoom.jpg"):
    """Detector on live frames with and without the traffic light zoom."""
    print(f"Traffic light zoom: {seconds:g} s of frames, detector with and without the zoom")
    import cv2
    from soundvision.geometry import CameraModel
    from soundvision.lightcheck import LiveLightCheck
    if detector is None:
        from soundvision.detector import make_detector
        try:
            detector = make_detector(cfg.detector)
        except Exception as exc:
            if not LAPTOP:
                bad(f"detector not available: {exc}")
                return False
            from soundvision.fakes import SizeLimitedLightDetector
            print(f"  no detector here ({exc}): using the stand-in that only finds the "
                  "simulator's traffic lights (pip install ultralytics for a real one)")
            detector = SizeLimitedLightDetector()
    if pose is None:
        pose = _pose_now(0.5)
    own_camera = camera is None
    if own_camera:
        try:
            camera = _camera()
        except Exception as exc:
            bad(f"cannot start camera: {exc}")
            return False
    model = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    chk = LiveLightCheck(detector, model, cfg)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        f, _ = camera.latest(1.0)
        if f is None:
            if getattr(camera, "finished", False):
                break
            continue
        chk.frame(f, pose)
    if own_camera:
        camera.stop()
    r = chk.report()
    if not r["frames"]:
        bad("no frames")
        return False
    ok(f"{r['frames']} frames; detector {r['detector_ms']} ms, zoom look {r['zoom_ms']} ms")
    ok(f"detector frame rate: {r['fps_without_zoom']} fps without the zoom, "
       f"{r['fps_with_zoom']} fps with it (one zoom look every {cfg.modules.light_zoom_every} frames)")
    ok(f"traffic lights found: {r['lights_without_zoom']} without the zoom "
       f"(in {r['frames_with_a_light_without_zoom']} frames), {r['lights_with_zoom']} with it "
       f"(in {r['frames_with_a_light_with_zoom']} frames)")
    if chk.best is not None:
        cv2.imwrite(out, chk.best[1])
        ok(f"saved {out}: the zoomed area, enlarged 2x, lights boxed (delete it afterwards)")
    return r


def check_soak(minutes: float = 15.0, every_s: float = 5.0, audio=None, detector=None) -> bool:
    print(f"Soak test: the full pipeline for {minutes:g} minutes"
          + (" (laptop: fake sensors)" if LAPTOP else " - run it on the power bank"))
    from soundvision.app import run_live
    from soundvision.soak import SoakLogger, default_path, verdict
    logger = SoakLogger(default_path(cfg.system.log_dir), every_s)
    run_live(cfg, hooks=[logger], max_seconds=minutes * 60.0, fake_sensors=LAPTOP,
             audio=audio, detector=detector)
    passed, lines = verdict(logger.rows, cfg)
    print(f"Soak result ({len(logger.rows)} rows in {logger.path}):")
    for line in lines:
        print("  " + line)
    print("  " + ("PASS" if passed else "FAIL"))
    return passed


CHECKS = {
    "camera": check_camera, "hailo": check_hailo, "imu": lambda: check_imu(120.0),
    "ultrasonic": lambda: check_ultrasonic(30.0), "radar": lambda: check_radar(30.0),
    "buttons": check_buttons, "audio": check_audio, "system": check_system,
}


def main(argv=None) -> int:
    import argparse
    global cfg, LAPTOP
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("check", nargs="?", default="all")
    ap.add_argument("amount", nargs="?", type=float,
                    help="seconds (radar, lights, imu, ultrasonic) or minutes (soak)")
    ap.add_argument("--laptop", action="store_true", help="no Pi: webcam and fake sensors")
    ap.add_argument("--video", help="camera frames from this video file (implies --laptop)")
    ap.add_argument("--config", default="config.yaml")
    ap.add_argument("--log", default="", help="radar: CSV of every target")
    ap.add_argument("--every", type=float, default=5.0, help="soak: seconds between rows")
    ap.add_argument("--verbose", action="store_true", help="also show libcamera's INFO and WARN lines")
    a = ap.parse_args(argv)
    from soundvision.capture import set_libcamera_verbose
    set_libcamera_verbose(a.verbose)
    LAPTOP = a.laptop or bool(a.video)
    cfg = load_config(a.config, laptop_overrides(a.video) if LAPTOP else None)
    if LAPTOP:
        cfg.system.systemd_watchdog = False
        cfg.system.show_hud = False
    n = a.amount
    if a.check == "all":
        results = {
            "system": check_system(), "camera": check_camera(), "hailo": check_hailo(), "imu": check_imu(),
            "ultrasonic": check_ultrasonic() if cfg.ultrasonic.enabled else True,
            "radar": check_radar() if cfg.radar.enabled else True, "audio": check_audio(),
        }
        print("\nSummary: " + ", ".join(f"{k} {'OK' if v else 'FAIL'}" for k, v in results.items()))
        return 0 if all(results.values()) else 1
    if a.check == "soak":
        return 0 if check_soak(n or 15.0, a.every) else 1
    if a.check == "lights":
        return 0 if check_lights(n or 30.0) else 1
    if a.check == "distance":
        return 0 if check_distance() else 1
    if a.check == "radar":
        return 0 if check_radar(n or 30.0, a.log, fake=LAPTOP) else 1
    if a.check == "imu" and n:
        return 0 if check_imu(n) else 1
    if a.check == "ultrasonic" and n:
        return 0 if check_ultrasonic(n) else 1
    if a.check not in CHECKS:
        print(__doc__)
        return 2
    return 0 if CHECKS[a.check]() else 1


if __name__ == "__main__":
    sys.exit(main())
