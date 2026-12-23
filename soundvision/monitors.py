"""Safety monitors that run beside the pipeline ("fail loudly, never silently").

  * view blocked / too dark / blurry (dirty or fogged lens)
  * processor temperature and under-voltage (Pi firmware flags)
  * frame rate too low
  * battery estimate (the power bank cannot report its charge)
  * device tilted too far (harness slipped)
"""
from __future__ import annotations

import logging
import math
import subprocess
from collections import deque
from pathlib import Path
from typing import List, Optional

import numpy as np

from .config import MonitorConfig, MountConfig
from .types import ModuleEvent, Pose, Priority, SystemStatus

log = logging.getLogger(__name__)

THERMAL_PATH = Path("/sys/class/thermal/thermal_zone0/temp")


def image_quality(frame_bgr: np.ndarray):
    """(mean brightness, sharpness) on a small grey copy of the frame."""
    import cv2

    small = cv2.resize(frame_bgr, (160, 120), interpolation=cv2.INTER_AREA)
    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    return float(gray.mean()), float(cv2.Laplacian(gray, cv2.CV_32F).var())


def read_temperature() -> Optional[float]:
    try:
        return int(THERMAL_PATH.read_text().strip()) / 1000.0
    except Exception:
        return None


def read_mem_available_mb(path: str = "/proc/meminfo") -> Optional[float]:
    """Free memory the system can hand out (MemAvailable), in MB."""
    try:
        with open(path) as f:
            for line in f:
                if line.startswith("MemAvailable:"):
                    return int(line.split()[1]) / 1024.0
    except (OSError, ValueError, IndexError):
        pass
    return None


def read_throttled() -> Optional[int]:
    """Pi firmware flags: bit 0 = under-voltage now, bit 2 = throttled now."""
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True,
                             text=True, timeout=1.0).stdout
        return int(out.strip().split("=")[1], 16)
    except Exception:
        return None


def memory_level(free_mb: Optional[float], warn_mb: float) -> int:
    """0 = fine, 1 = tight, 2 = low, 3 = critical (see MonitorConfig.mem_warn_mb)."""
    if free_mb is None:
        return 0
    if free_mb < warn_mb / 2:
        return 3
    if free_mb < warn_mb:
        return 2
    if free_mb < 2 * warn_mb:
        return 1
    return 0


class _Hold:
    """True only after a condition has held for `hold_s` seconds."""

    def __init__(self, hold_s: float):
        self.hold_s = hold_s
        self.since: Optional[float] = None

    def update(self, cond: bool, now: float) -> bool:
        if not cond:
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now - self.since >= self.hold_s


# No "camera not working" before the first frame until this long after the
# main loop started: loading the models and starting the camera takes a few
# seconds. Once frames have come, a gap of CAMERA_GAP_S is enough.
CAMERA_START_GRACE_S = 10.0
CAMERA_GAP_S = 1.5


class Monitors:
    def __init__(self, cfg: MonitorConfig, mount: MountConfig, start_time: float,
                 read_hw: bool = True):
        self.cfg = cfg
        self.mount = mount
        self.start_time = start_time
        self.read_hw = read_hw
        self.blocked = _Hold(cfg.blocked_hold_s)
        self.dark = _Hold(cfg.blocked_hold_s)
        self.blur = _Hold(cfg.blocked_hold_s * 2)
        self.slow = _Hold(cfg.slow_hold_s)
        self.tilt = _Hold(cfg.adjust_hold_s)
        self.frame_times: deque = deque(maxlen=30)
        self._hw_next = 0.0
        self.temperature: Optional[float] = None
        self.throttled: Optional[int] = None
        self.mem_mb: Optional[float] = None
        self.mem_low_mb: Optional[float] = None     # lowest seen, for the log
        self._battery_warned: set = set()
        self._camera_last_ok = start_time
        self._first_frame = False
        self._first_update: Optional[float] = None

    def frame(self, now: float) -> None:
        self.frame_times.append(now)
        self._camera_last_ok = now
        self._first_frame = True

    def camera_ok(self, now: float) -> bool:
        """False once frames have stopped for CAMERA_GAP_S, or if none has come
        at all within CAMERA_START_GRACE_S of the first update."""
        if self._first_frame:
            return now - self._camera_last_ok < CAMERA_GAP_S
        return now - self._first_update < CAMERA_START_GRACE_S

    def fps(self) -> float:
        if len(self.frame_times) < 2:
            return 0.0
        span = self.frame_times[-1] - self.frame_times[0]
        return (len(self.frame_times) - 1) / span if span > 0 else 0.0

    def battery_pct(self, now: float) -> float:
        """Estimate assuming the power bank was full at start-up."""
        hours = (now - self.start_time) / 3600.0
        usable = self.cfg.battery_wh * self.cfg.battery_usable_fraction
        used = hours * self.cfg.average_power_w
        return max(0.0, 100.0 * (1.0 - used / usable))

    def update(self, now: float, frame_bgr: Optional[np.ndarray], pose: Optional[Pose]) -> SystemStatus:
        st = SystemStatus()
        events: List[ModuleEvent] = []
        if self._first_update is None:
            self._first_update = now

        if frame_bgr is None:
            st.camera_ok = self.camera_ok(now)
        else:
            brightness, sharpness = image_quality(frame_bgr)
            st.view_blocked = self.blocked.update(brightness < self.cfg.dark_level, now)
            st.low_light = (not st.view_blocked) and self.dark.update(
                brightness < self.cfg.low_light_level, now)
            st.blurry = (not st.view_blocked) and self.blur.update(
                sharpness < self.cfg.blur_threshold, now)
        if not st.camera_ok:
            events.append(ModuleEvent("camera", ["camera not working"], Priority.SYSTEM, "system"))
        if st.view_blocked:
            events.append(ModuleEvent("view", ["view blocked"], Priority.SYSTEM, "system"))
        elif st.blurry:
            events.append(ModuleEvent("view", ["view unclear", "clean the lens"], Priority.SYSTEM, "system"))
        elif st.low_light:
            events.append(ModuleEvent("light", ["low light"], Priority.SYSTEM, "system"))

        st.fps = self.fps()
        st.slow = self.slow.update(0 < st.fps < self.cfg.min_fps, now)
        if st.slow:
            events.append(ModuleEvent("slow", ["system slow"], Priority.SYSTEM, "system"))

        if self.read_hw and now >= self._hw_next:
            self._hw_next = now + 5.0
            self.temperature = read_temperature()
            self.throttled = read_throttled()
            self.mem_mb = read_mem_available_mb()
            if self.mem_mb is not None and (self.mem_low_mb is None or self.mem_mb < self.mem_low_mb):
                self.mem_low_mb = self.mem_mb
                if self.mem_mb < 2 * self.cfg.mem_warn_mb:
                    log.warning("free memory down to %.0f MB", self.mem_mb)
        st.temperature_c = self.temperature
        st.hot = self.temperature is not None and self.temperature >= self.cfg.temp_warn_c
        if st.hot:
            events.append(ModuleEvent("hot", ["device hot", "reduced performance"], Priority.SYSTEM, "system"))
        st.undervoltage = bool(self.throttled is not None and self.throttled & 0x1)
        if st.undervoltage:
            events.append(ModuleEvent("power", ["power low"], Priority.SYSTEM, "system"))

        st.mem_available_mb = self.mem_mb
        st.memory_level = memory_level(self.mem_mb, self.cfg.mem_warn_mb)
        st.low_memory = st.memory_level >= 2
        if st.low_memory:
            events.append(ModuleEvent("memory", ["memory low", "obstacle warnings only"],
                                      Priority.SYSTEM, "system"))

        st.battery_pct = self.battery_pct(now)
        for level in sorted(self.cfg.battery_warn_pct, reverse=True):
            if st.battery_pct <= level and level not in self._battery_warned:
                self._battery_warned.add(level)
                events.append(ModuleEvent(f"battery{level}", ["battery", f"{level} percent"],
                                          Priority.SYSTEM, "system"))
                break

        if pose is not None and pose.from_imu:
            pitch = math.degrees(pose.pitch_rad)
            roll = math.degrees(pose.roll_rad)
            bad = (pitch < self.mount.pitch_min_deg or pitch > self.mount.pitch_max_deg
                   or abs(roll) > self.mount.roll_max_deg)
            st.pose_ok = not self.tilt.update(bad, now)
            if not st.pose_ok:
                events.append(ModuleEvent("tilt", ["adjust device"], Priority.SYSTEM, "system"))
        st.events = events
        return st
