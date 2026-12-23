"""HLK-LD2450 24 GHz radar on the upper back, facing backward (UART, 256000 baud).

Report frame (30 bytes):
    AA FF 03 00 | target1 (8) | target2 (8) | target3 (8) | 55 CC
Each target: x, y, speed, resolution as little-endian 16-bit values.
x, y (mm) and speed (cm/s) use sign-magnitude: top bit set = positive.
An all-zero slot means no target.

Sources disagree on which speed sign means "approaching", so closing speed is
worked out from how the distance changes instead of trusting the sign.
"""
from __future__ import annotations

import logging
import math
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

from ..config import RadarConfig
from ..types import Obstacle

log = logging.getLogger(__name__)

HEADER = b"\xAA\xFF\x03\x00"
TAIL = b"\x55\xCC"
FRAME_LEN = 30


def decode_sm16(lo: int, hi: int) -> int:
    """Sign-magnitude 16-bit value used by the LD2450 (top bit set = positive)."""
    mag = ((hi & 0x7F) << 8) | lo
    return mag if (hi & 0x80) else -mag


@dataclass
class RadarTarget:
    x_mm: int          # + = right of the sensor (seen from the sensor)
    y_mm: int          # distance out from the sensor
    speed_cms: int     # as reported (sign meaning not trusted)
    resolution_mm: int

    @property
    def distance_m(self) -> float:
        return math.hypot(self.x_mm, self.y_mm) / 1000.0


class LD2450Parser:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes) -> List[List[RadarTarget]]:
        """Return the target lists of all complete frames in data."""
        self.buf.extend(data)
        frames: List[List[RadarTarget]] = []
        while True:
            start = self.buf.find(HEADER)
            if start < 0:
                # keep the last 3 bytes in case a header is split across reads
                if len(self.buf) > 3:
                    del self.buf[:-3]
                break
            if start > 0:
                del self.buf[:start]
            if len(self.buf) < FRAME_LEN:
                break
            frame = bytes(self.buf[:FRAME_LEN])
            if frame[28:30] != TAIL:
                del self.buf[:1]  # false header; resync
                continue
            del self.buf[:FRAME_LEN]
            targets = []
            for i in range(3):
                o = 4 + i * 8
                chunk = frame[o:o + 8]
                if not any(chunk):
                    continue
                targets.append(RadarTarget(
                    x_mm=decode_sm16(chunk[0], chunk[1]),
                    y_mm=decode_sm16(chunk[2], chunk[3]),
                    speed_cms=decode_sm16(chunk[4], chunk[5]),
                    resolution_mm=chunk[6] | (chunk[7] << 8),
                ))
            frames.append(targets)
        return frames


class _RearTrack:
    def __init__(self, tid: int):
        self.id = tid
        self.history: deque = deque(maxlen=15)  # (t, distance, lateral)
        self.first_t: Optional[float] = None
        self.points = 0

    def add(self, t: float, dist: float, lat: float) -> None:
        if self.first_t is None:
            self.first_t = t
        self.points += 1
        self.history.append((t, dist, lat))

    def predicted(self, now: float) -> Tuple[float, float]:
        """Where the target should be now, from its recent speed (a bicycle moves
        0.5-0.7 m between two reports)."""
        t, d, lat = self.history[-1]
        return d - self.closing_speed() * (now - t), lat

    def established(self, min_points: int, max_jitter_m: float) -> bool:
        """Followed long enough, and moving smoothly (not a jumpy ghost)."""
        if self.points < min_points:
            return False
        pts = list(self.history)[-6:]
        if len(pts) < 3:
            return True
        t0 = pts[0][0]
        ts = [p[0] - t0 for p in pts]
        ds = [p[1] for p in pts]
        n = len(ts)
        mt, md = sum(ts) / n, sum(ds) / n
        var = sum((t - mt) ** 2 for t in ts)
        slope = sum((t - mt) * (d - md) for t, d in zip(ts, ds)) / var if var > 1e-9 else 0.0
        rms = math.sqrt(sum((d - (md + slope * (t - mt))) ** 2 for t, d in zip(ts, ds)) / n)
        return rms <= max_jitter_m

    def closing_speed(self, window_s: float = 0.8) -> float:
        pts = [p for p in self.history if self.history[-1][0] - p[0] <= window_s]
        if len(pts) < 3:
            return 0.0
        t0 = pts[0][0]
        ts = [p[0] - t0 for p in pts]
        ds = [p[1] for p in pts]
        n = len(ts)
        mt, md = sum(ts) / n, sum(ds) / n
        var = sum((t - mt) ** 2 for t in ts)
        if var < 1e-6:
            return 0.0
        slope = sum((t - mt) * (d - md) for t, d in zip(ts, ds)) / var
        return -slope


# The LD2450 sends a report about every 100 ms.
REPORT_PERIOD_S = 0.1


class Radar:
    """Keeps short tracks of rear targets and reports approaching ones.

    Every report updates the tracks as it arrives (in the reader thread), so
    none is lost however slowly the pipeline's frames come."""

    def __init__(self, cfg: RadarConfig, clock: Callable[[], float] = time.monotonic):
        self.cfg = cfg
        self.clock = clock
        self.parser = LD2450Parser()
        self._lock = threading.Lock()
        self._tracks: Dict[int, _RearTrack] = {}
        self._next_id = 1
        self._last_frame_t = -1e9
        self.reader = None
        # Called with (time, targets) for every report, before any filtering
        # (recordings, check_hardware.py radar --log).
        self.listeners: List[Callable[[float, List[RadarTarget]], None]] = []

    def start(self) -> "Radar":
        from .serial_reader import SerialReader
        self.reader = SerialReader(self.cfg.port, self.cfg.baudrate, self._on_bytes,
                                   name="radar").start()
        return self

    def stop(self) -> None:
        if self.reader:
            self.reader.stop()

    def _on_bytes(self, data: bytes) -> None:
        # Reports that arrive in one chunk (the reader thread was busy) were
        # sent about REPORT_PERIOD_S apart: give them those times, ending now,
        # not all the same time.
        reports = self.parser.feed(data)
        if not reports:
            return
        now = self.clock()
        for i, targets in enumerate(reports):
            self.push(targets, t=now - (len(reports) - 1 - i) * REPORT_PERIOD_S)

    def push(self, targets: List[RadarTarget], t: Optional[float] = None) -> bool:
        """Add a report. One no newer than the last is dropped (a duplicate or
        out of order), so each track's times always increase. Returns whether
        it was used."""
        now = self.clock() if t is None else t
        if now <= self._last_frame_t:
            return False
        for fn in self.listeners:
            fn(now, targets)
        with self._lock:
            self._last_frame_t = now
            # user frame: behind = negative forward; sensor's right = user's left
            points = [(tg.distance_m, -tg.x_mm / 1000.0) for tg in targets
                      if 0.1 < tg.distance_m <= self.cfg.max_range_m]
            # nearest-neighbour association with existing tracks
            unmatched = dict(self._tracks)
            for dist, lat in points:
                best, best_d = None, 9.9
                for tid, tr in unmatched.items():
                    pd, pl = tr.predicted(now)
                    d = math.hypot(dist - pd, lat - pl)
                    # until a track has a speed, allow for a fast rider (7 m/s)
                    gate = 0.8 if len(tr.history) >= 3 else 1.0
                    if d < gate and d < best_d:
                        best, best_d = tid, d
                if best is None:
                    tr = _RearTrack(self._next_id)
                    self._next_id += 1
                    self._tracks[tr.id] = tr
                else:
                    tr = unmatched.pop(best)
                tr.add(now, dist, lat)
            for tid, tr in list(self._tracks.items()):
                if now - tr.history[-1][0] > 1.0:
                    del self._tracks[tid]
        return True

    def is_working(self, now: float) -> bool:
        return now - self._last_frame_t <= self.cfg.stale_s

    def obstacles(self, now: float) -> List[Obstacle]:
        out: List[Obstacle] = []
        with self._lock:
            tracks = list(self._tracks.values())
        for tr in tracks:
            t, dist, lat = tr.history[-1]
            if now - t > self.cfg.stale_s:
                continue
            if not tr.established(self.cfg.min_track_points, self.cfg.max_jitter_m):
                continue            # too brief or jumpy: rain, leaves, the wearer's own arm
            closing = tr.closing_speed()
            ttc = dist / closing if closing > 0.05 else float("inf")
            out.append(Obstacle(source="radar", label="something", forward_m=-dist,
                                lateral_m=lat, in_corridor=False, closing_mps=closing,
                                ttc_s=ttc, track_id=tr.id, behind=True))
        return out

    def approaching(self, now: float) -> List[Obstacle]:
        return [o for o in self.obstacles(now)
                if o.closing_mps >= self.cfg.min_closing_mps and o.ttc_s <= self.cfg.alert_ttc_s]


def encode_frame(targets: List[Tuple[int, int, int]]) -> bytes:
    """Build a report frame from (x_mm, y_mm, speed_cms) tuples (for tests/sim)."""
    def enc(v: int) -> bytes:
        mag = min(abs(int(v)), 0x7FFF)
        hi = (mag >> 8) | (0x80 if v >= 0 else 0)
        return bytes([mag & 0xFF, hi])
    body = b""
    for i in range(3):
        if i < len(targets):
            x, y, s = targets[i]
            body += enc(x) + enc(y) + enc(s) + (360).to_bytes(2, "little")
        else:
            body += b"\x00" * 8
    return HEADER + body + TAIL
