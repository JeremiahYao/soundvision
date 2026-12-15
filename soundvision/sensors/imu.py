"""MPU-6050 (GY-521) tilt sensor on I2C, fused with a complementary filter.

Gives the camera pitch (positive = looking down) and roll (positive = right
side down) about 100 times a second, so distances stay right while the chest
bounces and the harness shifts.
"""
from __future__ import annotations

import logging
import math
import threading
import time
from typing import Callable, Optional, Sequence, Tuple

from ..config import ImuConfig, MountConfig
from ..types import Pose

log = logging.getLogger(__name__)

# MPU-6050 registers
PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_XOUT_H = 0x3B
WHO_AM_I = 0x75

ACCEL_SCALE = 16384.0  # LSB per g at +-2 g
GYRO_SCALE = 131.0     # LSB per deg/s at +-250 deg/s


def parse_axes(spec: str) -> Tuple[Tuple[int, float], ...]:
    """'x,-y,-z' -> ((0, 1.0), (1, -1.0), (2, -1.0)) for forward, right, down."""
    parts = [p.strip().lower() for p in spec.split(",")]
    if len(parts) != 3:
        raise ValueError(f"imu.axes must name 3 axes, got {spec!r}")
    out = []
    for p in parts:
        sign = -1.0 if p.startswith("-") else 1.0
        axis = p.lstrip("+-")
        if axis not in ("x", "y", "z"):
            raise ValueError(f"bad axis {p!r} in imu.axes")
        out.append(("xyz".index(axis), sign))
    if len({a for a, _ in out}) != 3:
        raise ValueError(f"imu.axes uses an axis twice: {spec!r}")
    # forward x right must equal down (a rotation, not a mirror image),
    # otherwise the gyro signs come out wrong.
    perm = [a for a, _ in out]
    inversions = sum(1 for i in range(3) for j in range(i + 1, 3) if perm[i] > perm[j])
    det = (-1) ** inversions * out[0][1] * out[1][1] * out[2][1]
    if det < 0:
        raise ValueError(
            f"imu.axes {spec!r} is a mirror image; flip the sign of one axis "
            "(forward, right, down must be a right-handed set)")
    return tuple(out)


def to_device(vec: Sequence[float], axes) -> Tuple[float, float, float]:
    return tuple(vec[i] * s for i, s in axes)  # (forward, right, down)


def accel_angles(f: float, r: float, d: float) -> Tuple[float, float]:
    """Pitch and roll from the accelerometer alone (device frame, in g).

    At rest the accelerometer measures +1 g pointing up. Level device: (0, 0, -1).
    """
    pitch = math.atan2(-f, math.hypot(r, d))      # nose down -> forward axis reads -g*sin
    roll = math.atan2(-r, -d)                    # right side down -> right axis reads -g*sin
    return pitch, roll


class ComplementaryFilter:
    def __init__(self, gyro_weight: float = 0.98):
        self.k = gyro_weight
        self.pitch: Optional[float] = None
        self.roll: Optional[float] = None

    def update(self, accel_frd, gyro_frd_rad, dt: float) -> Tuple[float, float]:
        ap, ar = accel_angles(*accel_frd)
        if self.pitch is None or dt <= 0 or dt > 0.5:
            self.pitch, self.roll = ap, ar
            return ap, ar
        gf, gr, _ = gyro_frd_rad
        # Positive rotation about the right axis lifts the nose (right-handed
        # forward/right/down frame), so pitch-down rate = -gr. Roll rate = +gf.
        # When the accelerometer disagrees a lot with 1 g (bouncing), trust it less.
        mag = math.sqrt(sum(a * a for a in accel_frd))
        k = self.k if abs(mag - 1.0) < 0.15 else min(0.995, self.k + 0.015)
        self.pitch = k * (self.pitch - gr * dt) + (1 - k) * ap
        self.roll = k * (self.roll + gf * dt) + (1 - k) * ar
        return self.pitch, self.roll


class MPU6050:
    def __init__(self, cfg: ImuConfig, mount: MountConfig,
                 clock: Callable[[], float] = time.monotonic):
        self.cfg = cfg
        self.mount = mount
        self.clock = clock
        self.axes = parse_axes(cfg.axes)
        self.filter = ComplementaryFilter(cfg.gyro_weight)
        self._lock = threading.Lock()
        self._pose: Optional[Pose] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self.gyro_bias = (0.0, 0.0, 0.0)
        self.error: Optional[str] = None

    def start(self) -> "MPU6050":
        from smbus2 import SMBus  # pip install smbus2

        self.bus = SMBus(self.cfg.i2c_bus)
        who = self.bus.read_byte_data(self.cfg.address, WHO_AM_I)
        if who not in (0x68, 0x70, 0x72, 0x98):  # MPU-6050 and common clones
            log.warning("unexpected IMU WHO_AM_I 0x%02x; continuing", who)
        self.bus.write_byte_data(self.cfg.address, PWR_MGMT_1, 0x01)   # wake, PLL clock
        self.bus.write_byte_data(self.cfg.address, SMPLRT_DIV, 9)      # 1 kHz / 10 = 100 Hz
        self.bus.write_byte_data(self.cfg.address, CONFIG, 0x03)       # 44 Hz low-pass
        self.bus.write_byte_data(self.cfg.address, GYRO_CONFIG, 0x00)  # +-250 deg/s
        self.bus.write_byte_data(self.cfg.address, ACCEL_CONFIG, 0x00)  # +-2 g
        time.sleep(0.05)
        self._calibrate_gyro()
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="imu", daemon=True)
        self._thread.start()
        return self

    def _read_raw(self):
        data = self.bus.read_i2c_block_data(self.cfg.address, ACCEL_XOUT_H, 14)

        def s16(i):
            v = (data[i] << 8) | data[i + 1]
            return v - 65536 if v & 0x8000 else v
        accel = (s16(0) / ACCEL_SCALE, s16(2) / ACCEL_SCALE, s16(4) / ACCEL_SCALE)
        gyro = tuple(math.radians(s16(i) / GYRO_SCALE) for i in (8, 10, 12))
        return accel, gyro

    def _calibrate_gyro(self, samples: int = 100) -> None:
        """Average the gyro for about a second at start-up (keep the device still)."""
        sums = [0.0, 0.0, 0.0]
        n = 0
        for _ in range(samples):
            try:
                _, g = self._read_raw()
            except OSError:
                continue
            for i in range(3):
                sums[i] += g[i]
            n += 1
            time.sleep(0.005)
        if n:
            self.gyro_bias = tuple(s / n for s in sums)

    def _loop(self) -> None:
        period = 1.0 / self.cfg.rate_hz
        last = time.monotonic()
        while self._running:
            try:
                accel, gyro = self._read_raw()
            except OSError as exc:
                self.error = str(exc)
                time.sleep(0.1)
                continue
            now = time.monotonic()
            dt = now - last
            last = now
            gyro = tuple(g - b for g, b in zip(gyro, self.gyro_bias))
            self.update(to_device(accel, self.axes), to_device(gyro, self.axes), dt)
            time.sleep(max(0.0, period - (time.monotonic() - now)))

    def update(self, accel_frd, gyro_frd, dt: float) -> Pose:
        pitch, roll = self.filter.update(accel_frd, gyro_frd, dt)
        pose = Pose(pitch_rad=pitch + math.radians(self.mount.imu_pitch_offset_deg),
                    roll_rad=roll + math.radians(self.mount.imu_roll_offset_deg),
                    from_imu=True, timestamp=self.clock())
        with self._lock:
            self._pose = pose
        return pose

    def pose(self, now: float, max_age: float = 0.3) -> Optional[Pose]:
        with self._lock:
            p = self._pose
        if p is None or now - p.timestamp > max_age:
            return None
        return p

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        try:
            self.bus.close()
        except Exception:
            pass


class PoseSource:
    """IMU pose when available, otherwise the nominal mount angle."""

    def __init__(self, mount: MountConfig, imu: Optional[MPU6050] = None):
        self.mount = mount
        self.imu = imu

    def get(self, now: float) -> Pose:
        if self.imu is not None:
            p = self.imu.pose(now)
            if p is not None:
                return p
        return Pose(math.radians(self.mount.nominal_pitch_deg), 0.0, from_imu=False,
                    timestamp=now)

    def imu_working(self, now: float) -> bool:
        return self.imu is not None and self.imu.pose(now) is not None
