"""Soak test: run the normal pipeline for a while and log what the Pi is doing.

    python tools/check_hardware.py soak 15          on the Pi, on the power bank
    python tools/check_hardware.py soak 1 --laptop  on a laptop (webcam, fake sensors)

Every `every_s` seconds a row goes to logs/soak_<date>.csv. At the end:
pass/fail for the lowest free memory, any under-voltage, the highest
temperature and the lowest frame rate.
"""
from __future__ import annotations

import csv
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

from .config import Config
from .monitors import read_mem_available_mb, read_temperature, read_throttled

FIELDS = ["time_s", "free_mb", "soundvision_mb", "zram_used_mb", "temp_c",
          "undervoltage_now", "undervoltage_since_boot", "throttled_now", "throttled_since_boot",
          "fps", "memory_level", "dropped"]

# vcgencmd get_throttled bits (Raspberry Pi documentation, "get_throttled")
UNDERVOLT_NOW, THROTTLED_NOW = 0x1, 0x4
UNDERVOLT_EVER, THROTTLED_EVER = 0x10000, 0x40000


def read_own_mb(path: str = "/proc/self/status") -> Optional[float]:
    """Memory SoundVision itself holds in RAM (VmRSS), in MB."""
    try:
        with open(path) as f:
            for line in f:
                if line.startswith("VmRSS:"):
                    return int(line.split()[1]) / 1024.0
    except (OSError, ValueError, IndexError):
        pass
    return None


def read_zram_used_mb(path: str = "/proc/swaps") -> Optional[float]:
    """How much is swapped out to compressed memory (zram), in MB."""
    try:
        used, found = 0, False
        with open(path) as f:
            for line in f:
                parts = line.split()
                if parts and parts[0].startswith("/dev/zram"):
                    used += int(parts[3])
                    found = True
        return used / 1024.0 if found else None
    except (OSError, ValueError, IndexError):
        return None


DEFAULT_READERS: Dict[str, Callable[[], Optional[float]]] = {
    "free_mb": read_mem_available_mb, "soundvision_mb": read_own_mb,
    "zram_used_mb": read_zram_used_mb, "temp_c": read_temperature, "throttled": read_throttled,
}


def default_path(log_dir: str) -> Path:
    return Path(log_dir) / f"soak_{time.strftime('%Y-%m-%d_%H%M')}.csv"


class SoakLogger:
    """A run_live hook: one row every `every_s` seconds."""

    def __init__(self, path: Path, every_s: float = 5.0,
                 readers: Optional[Dict[str, Callable[[], Optional[float]]]] = None):
        self.path = Path(path)
        self.every_s = every_s
        self.readers = dict(DEFAULT_READERS, **(readers or {}))
        self.rows: List[dict] = []
        self._next = None
        self._t0 = 0.0
        self._fh = None
        self._w = None

    def on_start(self, live) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = open(self.path, "w", newline="", encoding="utf-8")
        self._w = csv.DictWriter(self._fh, fieldnames=FIELDS)
        self._w.writeheader()
        self._t0 = time.monotonic()
        print(f"Soak test: a row every {self.every_s:g} s to {self.path}")

    def on_step(self, live, frame, res, now: float) -> None:
        if self._next is None:
            self._next = now + self.every_s          # first row after the warm-up
        if now < self._next:
            return
        self._next += self.every_s
        self.sample(now - self._t0, res.status.fps if res is not None else None,
                    getattr(live.pipe, "memory_level", 0), getattr(live.pipe, "dropped", []))

    def sample(self, t: float, fps: Optional[float], level: int = 0, dropped=()) -> dict:
        r = {k: fn() for k, fn in self.readers.items()}
        thr = r.pop("throttled")
        row = {"time_s": round(t, 1), "fps": None if fps is None else round(fps, 1),
               "memory_level": level, "dropped": "; ".join(dropped)}
        for k, v in r.items():
            row[k] = None if v is None else round(v, 1)
        if thr is None:
            row.update(undervoltage_now=None, undervoltage_since_boot=None,
                       throttled_now=None, throttled_since_boot=None)
        else:
            row.update(undervoltage_now=int(bool(thr & UNDERVOLT_NOW)),
                       undervoltage_since_boot=int(bool(thr & UNDERVOLT_EVER)),
                       throttled_now=int(bool(thr & THROTTLED_NOW)),
                       throttled_since_boot=int(bool(thr & THROTTLED_EVER)))
        self.rows.append(row)
        if self._w is not None:
            self._w.writerow(row)
            self._fh.flush()
        print(f"  {row['time_s']:7.0f} s  free {_fmt(row['free_mb'])} MB  "
              f"SoundVision {_fmt(row['soundvision_mb'])} MB  zram {_fmt(row['zram_used_mb'])} MB  "
              f"{_fmt(row['temp_c'])} C  fps {_fmt(row['fps'])}"
              + ("  UNDER-VOLTAGE" if row["undervoltage_now"] else ""), flush=True)
        return row

    def on_stop(self, live) -> None:
        if self._fh is not None:
            self._fh.close()


def _fmt(v) -> str:
    return "n/a" if v is None else f"{v:.0f}"


def verdict(rows: List[dict], cfg: Config) -> Tuple[bool, List[str]]:
    """Pass/fail lines for a soak run. A value that could not be read (on a
    laptop: under-voltage, often temperature) is reported, not failed."""
    lines: List[str] = []
    ok = True
    if not rows:
        return False, ["FAIL  no rows: the soak test ended before the first sample"]
    mon = cfg.monitors

    def col(name):
        return [r[name] for r in rows if r.get(name) is not None]

    def line(good: bool, text: str):
        nonlocal ok
        ok &= good
        lines.append(f"{'OK  ' if good else 'FAIL'}  {text}")

    free = col("free_mb")
    if free:
        low = min(free)
        line(low >= mon.mem_warn_mb, f"lowest free memory {low:.0f} MB (warns below {mon.mem_warn_mb:.0f} MB)"
             + ("; under twice that, so extras would be switched off" if low < 2 * mon.mem_warn_mb else ""))
    else:
        lines.append("n/a   free memory not readable here")
    own = col("soundvision_mb")
    if own:
        lines.append(f"info  SoundVision used {min(own):.0f}-{max(own):.0f} MB"
                     + (f" (grew by {own[-1] - own[0]:.0f} MB)" if len(own) > 1 else ""))
    zram = col("zram_used_mb")
    if zram:
        lines.append(f"info  zram used up to {max(zram):.0f} MB")
    uv = col("undervoltage_since_boot") + col("undervoltage_now")
    if uv:
        line(not any(uv), "no under-voltage" if not any(uv) else
             "UNDER-VOLTAGE seen: the power bank or its cable can't keep up (see README, Power)")
    else:
        lines.append("n/a   under-voltage flags (vcgencmd) not available here")
    thr = col("throttled_since_boot") + col("throttled_now")
    if thr and any(thr):
        lines.append("warn  the processor was slowed down (throttled) at some point")
    temp = col("temp_c")
    if temp:
        hi = max(temp)
        line(hi < mon.temp_warn_c, f"highest temperature {hi:.0f} C (warns at {mon.temp_warn_c:.0f} C)")
    else:
        lines.append("n/a   temperature not readable here")
    fps = col("fps")
    if fps:
        lo = min(fps)
        line(lo >= mon.min_fps, f"lowest frame rate {lo:.1f} fps (says 'system slow' below {mon.min_fps:g})")
    else:
        line(False, "no frame rate: no camera frames arrived")
    dropped = [r["dropped"] for r in rows if r.get("dropped")]
    if dropped:
        line(False, f"switched off to save memory: {dropped[-1]}")
    return ok, lines
