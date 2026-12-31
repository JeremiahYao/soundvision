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
from typing import Callable, List, Optional, Tuple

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


# The A02YYUW sends a reading about every 100 ms.
READING_PERIOD_S = 0.1


class Ultrasonic:
    """Thread-safe latest reading in metres, with a short history.

    Every reading is kept with its own time (strictly increasing), so the
    pipeline can use all the readings that came since its previous frame, not
    only the newest: below 10 frames a second there is often more than one."""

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
        # Readings that arrive in one chunk (the reader thread was busy) were
        # sent about READING_PERIOD_S apart: give them those times, ending now,
        # not all the same time (that would look like a huge closing speed).
        mms = self.parser.feed(data)
        if not mms:
            return
        now = self.clock()
        for i, mm in enumerate(mms):
            self.push(mm / 1000.0, t=now - (len(mms) - 1 - i) * READING_PERIOD_S)

    def push(self, metres: float, t: Optional[float] = None) -> bool:
        """Add a reading. One no newer than the last is dropped (a duplicate or
        out of order), so the times always increase. Returns whether it was kept."""
        t = self.clock() if t is None else t
        with self._lock:
            if self._history and t <= self._history[-1][0]:
                return False
            self._history.append((t, metres))
        for fn in self.listeners:
            fn(t, metres)
        return True

    def readings_between(self, after: Optional[float], before: Optional[float]) -> List[Tuple[float, float]]:
        """Readings (time, metres) with after < time < before, oldest first:
        those that came since the previous frame, apart from the newest."""
        if after is None or before is None:
            return []
        with self._lock:
            return [(t, m) for t, m in self._history if after < t < before]

    def as_obstacle(self, m: float, device_pitch_rad: float, camera_height_m: float) -> Optional[float]:
        """A reading that is a real obstacle: in range and not the ground echo; else None."""
        if not (self.cfg.min_m <= m <= self.cfg.max_m):
            return None
        echo = self.ground_echo_m(device_pitch_rad, camera_height_m)
        if m >= echo - self.cfg.ground_echo_margin_m:
            return None
        return m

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

    def too_close(self, now: float) -> bool:
        """The newest reading is fresh but nearer than min_m: something (a glass
        door, a wall) is right in front, too close to measure. It is not an
        obstacle reading (latest() gives None), but it is never "path clear"
        either: standing at a glass door the camera can't see, "path clear"
        used to come 4 s after the "stop"."""
        with self._lock:
            if not self._history:
                return False
            t, m = self._history[-1]
        return now - t <= self.cfg.stale_s and m < self.cfg.min_m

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
        return self.as_obstacle(m, device_pitch_rad, camera_height_m)

    def is_working(self, now: float) -> bool:
        with self._lock:
            return bool(self._history) and now - self._history[-1][0] <= self.cfg.stale_s
