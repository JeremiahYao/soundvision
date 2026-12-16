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
"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from soundvision.config import load_config  # noqa: E402

cfg = load_config("config.yaml")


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


def check_radar(seconds: float = 2.0) -> bool:
    print("Rear radar (HLK-LD2450)")
    from soundvision.sensors.radar import Radar
    try:
        r = Radar(cfg.radar).start()
    except Exception as exc:
        bad(f"{exc} (enable the second UART; see README wiring)")
        return False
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
    r.stop()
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
    return good and gb >= 4


CHECKS = {
    "camera": check_camera, "hailo": check_hailo, "imu": lambda: check_imu(120.0),
    "ultrasonic": lambda: check_ultrasonic(30.0), "radar": lambda: check_radar(30.0),
    "buttons": check_buttons, "audio": check_audio, "system": check_system,
}

if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    if which == "all":
        results = {
            "system": check_system(), "camera": check_camera(), "hailo": check_hailo(), "imu": check_imu(),
            "ultrasonic": check_ultrasonic() if cfg.ultrasonic.enabled else True,
            "radar": check_radar() if cfg.radar.enabled else True, "audio": check_audio(),
        }
        print("\nSummary: " + ", ".join(f"{k} {'OK' if v else 'FAIL'}" for k, v in results.items()))
        sys.exit(0 if all(results.values()) else 1)
    if which not in CHECKS:
        print(__doc__)
        sys.exit(2)
    sys.exit(0 if CHECKS[which]() else 1)
