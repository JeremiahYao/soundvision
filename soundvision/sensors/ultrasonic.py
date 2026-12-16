"""DFRobot A02YYUW waterproof ultrasonic sensor (UART, 9600 baud).

Frame: 0xFF, DATA_H, DATA_L, SUM   where SUM = (0xFF + DATA_H + DATA_L) & 0xFF
Distance in millimetres = DATA_H * 256 + DATA_L.
Leave the sensor's RX wire unconnected (or tied to 3.3 V) for the filtered
"processed value" output at about 10 readings a second.
"""
from __future__ import annotations

import logging
import math
import threading
import time
from collections import deque
from typing import Callable, List, Optional

from ..config import UltrasonicConfig

log = logging.getLogger(__name__)


class A02Parser:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes) -> List[int]:
        """Return the distances (mm) of all complete, valid frames in data."""
        self.buf.extend(data)
        out: List[int] = []
        while len(self.buf) >= 4:
            if self.buf[0] != 0xFF:
                del self.buf[0]
                continue
            h, l, s = self.buf[1], self.buf[2], self.buf[3]
            if ((0xFF + h + l) & 0xFF) == s:
                out.append(h * 256 + l)
                del self.buf[:4]
            else:
                del self.buf[0]
        if len(self.buf) > 64:
            del self.buf[:-4]
        return out


class Ultrasonic:
    """Thread-safe latest reading in metres, with a short history."""

    def __init__(self, cfg: UltrasonicConfig, clock: Callable[[], float] = time.monotonic):
        self.cfg = cfg
        self.clock = clock
        self.parser = A02Parser()
        self._lock = threading.Lock()
        self._history = deque(maxlen=20)  # (t, metres)
        self.reader = None
        # Called with (time, metres) for every raw reading (recordings, logs).
        self.listeners: List[Callable[[float, float], None]] = []

    def start(self) -> "Ultrasonic":
        from .serial_reader import SerialReader
        self.reader = SerialReader(self.cfg.port, self.cfg.baudrate, self._on_bytes,
                                   name="ultrasonic").start()
        return self

    def stop(self) -> None:
        if self.reader:
            self.reader.stop()

    def _on_bytes(self, data: bytes) -> None:
        for mm in self.parser.feed(data):
            self.push(mm / 1000.0)

    def push(self, metres: float, t: Optional[float] = None) -> None:
        t = self.clock() if t is None else t
        with self._lock:
            self._history.append((t, metres))
        for fn in self.listeners:
            fn(t, metres)

    def latest(self, now: float) -> Optional[float]:
        """Newest reading in metres, or None if missing/stale/out of range."""
        with self._lock:
            if not self._history:
                return None
            t, m = self._history[-1]
        if now - t > self.cfg.stale_s:
            return None
        if not (self.cfg.min_m <= m <= self.cfg.max_m):
            return None
        return m

    def reading_time(self) -> Optional[float]:
        """When the newest reading arrived (clock time), or None."""
        with self._lock:
            return self._history[-1][0] if self._history else None

    def history(self) -> List[tuple]:
        with self._lock:
            return list(self._history)

    def ground_echo_m(self, device_pitch_rad: float, camera_height_m: float) -> float:
        """Distance at which the lower edge of the beam would hit flat ground.
        The sensor sits ultrasonic.below_camera_m below the camera lens."""
        angle = device_pitch_rad + math.radians(self.cfg.mount_pitch_deg + self.cfg.half_beam_deg)
        if angle <= math.radians(2.0):
            return float("inf")
        return max(camera_height_m - self.cfg.below_camera_m, 0.05) / math.sin(angle)

    def obstacle_distance(self, now: float, device_pitch_rad: float,
                          camera_height_m: float) -> Optional[float]:
        """Reading that is a real obstacle (not a ground echo), or None."""
        m = self.latest(now)
        if m is None:
            return None
        echo = self.ground_echo_m(device_pitch_rad, camera_height_m)
        if m >= echo - self.cfg.ground_echo_margin_m:
            return None
        return m

    def is_working(self, now: float) -> bool:
        with self._lock:
            return bool(self._history) and now - self._history[-1][0] <= self.cfg.stale_s
