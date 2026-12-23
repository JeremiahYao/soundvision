"""Camera capture that always hands out the newest frame.

A background thread keeps reading frames and overwrites a single slot, so the
pipeline never processes a stale frame (PDD: "always take the newest frame and
drop stale ones").
"""
from __future__ import annotations

import logging
import os
import threading
import time
from typing import Callable, Optional, Tuple

import numpy as np

from .config import CameraConfig

log = logging.getLogger(__name__)

_ROTATIONS = (0, 90, 180, 270)


def capture_size(cfg: CameraConfig) -> Tuple[int, int]:
    """(width, height) to read from the camera: the picture size before it is
    turned upright. A portrait 360 x 640 picture is read as 640 x 360."""
    if cfg.rotate_deg % 360 in (90, 270):
        return cfg.height, cfg.width
    return cfg.width, cfg.height


def upright(frame: np.ndarray, cfg: CameraConfig) -> np.ndarray:
    """Apply the configured flips, then turn the picture upright."""
    import cv2
    if cfg.hflip or cfg.vflip:
        code = -1 if (cfg.hflip and cfg.vflip) else (1 if cfg.hflip else 0)
        frame = cv2.flip(frame, code)
    rot = cfg.rotate_deg % 360
    if rot not in _ROTATIONS:
        raise ValueError(f"camera.rotate_deg must be 0, 90, 180 or 270, not {cfg.rotate_deg}")
    if rot == 90:
        frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
    elif rot == 270:
        frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
    elif rot == 180:
        frame = cv2.rotate(frame, cv2.ROTATE_180)
    return frame


class LatestFrameCamera:
    """Base class: subclasses implement _open(), _read() and _close()."""

    name = "camera"

    def __init__(self, cfg: CameraConfig, clock: Callable[[], float] = time.monotonic):
        self.cfg = cfg
        self.clock = clock
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._frame: Optional[np.ndarray] = None
        self._stamp = 0.0
        self._seq = 0
        self._taken_seq = 0
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self.error: Optional[str] = None
        self.finished = False

    # subclass hooks
    def _open(self) -> None:
        raise NotImplementedError

    def _read(self) -> Optional[np.ndarray]:
        raise NotImplementedError

    def _close(self) -> None:
        pass

    def start(self) -> "LatestFrameCamera":
        if self.cfg.rotate_deg % 360 not in _ROTATIONS:
            raise ValueError(f"camera.rotate_deg must be 0, 90, 180 or 270, not {self.cfg.rotate_deg}")
        self._open()
        self._running = True
        self._thread = threading.Thread(target=self._loop, name=self.name, daemon=True)
        self._thread.start()
        return self

    def _loop(self) -> None:
        failures = 0
        while self._running:
            try:
                frame = self._read()
            except Exception as exc:  # camera unplugged, driver error...
                frame = None
                self.error = str(exc)
                log.warning("camera read failed: %s", exc)
            if frame is None:
                if self.finished:
                    break
                failures += 1
                time.sleep(min(0.5, 0.02 * failures))
                continue
            failures = 0
            frame = upright(frame, self.cfg)
            with self._cond:
                self._frame = frame
                self._stamp = self.clock()
                self._seq += 1
                self._cond.notify_all()
        with self._cond:
            self._cond.notify_all()

    def latest(self, timeout: float = 1.0) -> Tuple[Optional[np.ndarray], float]:
        """Wait for a frame newer than the last one returned (newest wins)."""
        deadline = time.monotonic() + timeout
        with self._cond:
            while self._seq == self._taken_seq and self._running and not self.finished:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None, 0.0
                self._cond.wait(remaining)
            if self._seq == self._taken_seq:
                return None, 0.0
            self._taken_seq = self._seq
            return self._frame, self._stamp

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)
        try:
            self._close()
        except Exception:
            pass


# libcamera (the C++ library under Picamera2) writes INFO and WARN lines to
# the terminal for every camera start. LIBCAMERA_LOG_LEVELS, read when libcamera
# starts, keeps only errors, unless --verbose (or the variable is set already).
_libcamera_verbose = False


def set_libcamera_verbose(verbose: bool) -> None:
    """--verbose: let libcamera's INFO/WARN lines through. Call before the camera starts."""
    global _libcamera_verbose
    _libcamera_verbose = bool(verbose)
    quiet_libcamera()


def quiet_libcamera(env=None) -> None:
    """Keep only libcamera's errors. Must run before picamera2 is imported."""
    env = os.environ if env is None else env
    if not _libcamera_verbose:
        env.setdefault("LIBCAMERA_LOG_LEVELS", "*:ERROR")


class PiCamera(LatestFrameCamera):
    """Ribbon-cable camera through Picamera2 (libcamera)."""

    name = "picamera"

    def _open(self) -> None:
        quiet_libcamera()                 # before the import: libcamera reads it as it starts
        from picamera2 import Picamera2  # installed with: sudo apt install python3-picamera2

        self.cam = Picamera2()
        size = capture_size(self.cfg)
        # Ask for the binned full-sensor mode so the whole wide view is kept
        # (the default mode for small sizes may crop the sensor).
        sensor_modes = getattr(self.cam, "sensor_modes", []) or []
        raw = None
        best = None
        for mode in sensor_modes:
            msize = mode.get("size")
            crop = mode.get("crop_limits")
            if not msize:
                continue
            full = crop is None or (crop[0] == 0 and crop[1] == 0)
            fps_ok = mode.get("fps", 30) >= self.cfg.fps
            if full and fps_ok and (best is None or msize[0] < best[0]):
                best = msize
        if best:
            raw = {"size": best}
        kwargs = dict(
            main={"size": size, "format": "RGB888"},  # RGB888 = BGR byte order, as OpenCV expects
            controls={"FrameRate": float(self.cfg.fps)},
            buffer_count=4,
        )
        try:
            # Preferred on the Pi 5: choose the sensor mode directly.
            config = self.cam.create_video_configuration(
                sensor={"output_size": best} if best else {}, **kwargs)
        except TypeError:
            # Older Picamera2 without the `sensor` argument.
            config = self.cam.create_video_configuration(raw=raw or {}, **kwargs)
        self.cam.configure(config)
        self._set_focus()
        if self.cfg.short_exposure:
            try:
                from libcamera import controls
                self.cam.set_controls({"AeExposureMode": controls.AeExposureModeEnum.Short})
            except Exception as exc:
                log.info("short exposure mode not available: %s", exc)
        self.cam.start()
        log.info("Picamera2 started at %sx%s (sensor mode %s)", size[0], size[1], best)

    def _set_focus(self) -> None:
        """Fixed focus (cameras with a focus motor, e.g. Camera Module 3)."""
        if self.cfg.focus_dioptres < 0:
            return
        if "LensPosition" not in (getattr(self.cam, "camera_controls", None) or {}):
            return
        try:
            from libcamera import controls
            self.cam.set_controls({"AfMode": controls.AfModeEnum.Manual,
                                   "LensPosition": float(self.cfg.focus_dioptres)})
            log.info("focus fixed at %.2f dioptres", self.cfg.focus_dioptres)
        except Exception as exc:
            log.info("could not fix the focus: %s", exc)

    def _read(self) -> Optional[np.ndarray]:
        return self.cam.capture_array("main")

    def _close(self) -> None:
        self.cam.stop()
        self.cam.close()


class OpenCVCamera(LatestFrameCamera):
    """USB webcam (e.g. a laptop camera) or a video file."""

    name = "opencv"

    def __init__(self, cfg: CameraConfig, source, realtime_file: bool = True,
                 clock: Callable[[], float] = time.monotonic):
        super().__init__(cfg, clock)
        self.source = source
        self.is_file = isinstance(source, str)
        self.realtime_file = realtime_file
        self._file_fps = 30.0
        self._next_t = 0.0

    def _open(self) -> None:
        import cv2
        self.cap = cv2.VideoCapture(self.source)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera/video {self.source!r}")
        if not self.is_file:
            w, h = capture_size(self.cfg)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            self.cap.set(cv2.CAP_PROP_FPS, self.cfg.fps)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        else:
            self._file_fps = self.cap.get(cv2.CAP_PROP_FPS) or 30.0

    def _read(self) -> Optional[np.ndarray]:
        import cv2
        if self.is_file and self.realtime_file:
            now = time.monotonic()
            if now < self._next_t:
                time.sleep(self._next_t - now)
            self._next_t = max(now, self._next_t) + 1.0 / self._file_fps
        ok, frame = self.cap.read()
        if not ok:
            if self.is_file:
                self.finished = True
            return None
        w, h = capture_size(self.cfg)
        if frame.shape[1] != w or frame.shape[0] != h:
            frame = cv2.resize(frame, (w, h))
        return frame

    def _close(self) -> None:
        self.cap.release()


class NoCamera:
    """Stand-in when the camera fails to start: the rest of the device keeps
    working (ultrasonic, radar) and the monitors announce "camera not working"."""

    finished = False
    error = "camera failed to start"

    def start(self) -> "NoCamera":
        return self

    def latest(self, timeout: float = 1.0):
        time.sleep(min(timeout, 0.1))
        return None, 0.0

    def stop(self) -> None:
        pass


def make_camera(cfg: CameraConfig) -> LatestFrameCamera:
    src = cfg.source
    if src == "picamera":
        return PiCamera(cfg)
    if src.startswith("opencv:"):
        return OpenCVCamera(cfg, int(src.split(":", 1)[1]))
    return OpenCVCamera(cfg, src)
