"""systemd integration: tell systemd we started and are still alive.

With WatchdogSec= in the service file, systemd restarts SoundVision if the
main loop freezes for that long. If the program crashes, Restart=always
brings it back, and on the next start the user hears "SoundVision restarted".
A clean stop (systemctl stop, Ctrl+C) and a run started by hand say
"SoundVision ready" (see restart_words).
"""
from __future__ import annotations

import logging
import os
import socket
import time
from pathlib import Path

log = logging.getLogger(__name__)


def sd_notify(message: str) -> bool:
    addr = os.environ.get("NOTIFY_SOCKET")
    if not addr:
        return False
    if addr.startswith("@"):
        addr = "\0" + addr[1:]
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
            sock.connect(addr)
            sock.sendall(message.encode())
        return True
    except OSError:
        return False


class Watchdog:
    def __init__(self, enabled: bool = True, interval_s: float = 2.0):
        self.enabled = enabled
        self.interval_s = interval_s
        self._last = 0.0

    def ready(self) -> None:
        if self.enabled:
            sd_notify("READY=1")

    def ping(self) -> None:
        if not self.enabled:
            return
        now = time.monotonic()
        if now - self._last >= self.interval_s:
            self._last = now
            sd_notify("WATCHDOG=1")

    def stopping(self) -> None:
        if self.enabled:
            sd_notify("STOPPING=1")


def started_by_systemd(env=None) -> bool:
    """True when systemd started us as the service (Type=notify gives the
    service NOTIFY_SOCKET; a program started by hand in a shell has none)."""
    env = os.environ if env is None else env
    return bool(env.get("NOTIFY_SOCKET"))


def restart_words(previous_run_crashed: bool, env=None) -> list:
    """What to say at start-up. "restarted" only when the service is started
    again after the last run did not end cleanly (a crash, or the watchdog
    killing a frozen loop). A run started by hand is never an automatic
    restart, whatever happened before."""
    if previous_run_crashed and started_by_systemd(env):
        return ["soundvision restarted"]
    return ["soundvision ready"]


class CrashMarker:
    """A file that exists while running; if it is still there at start-up,
    the previous run did not exit cleanly."""

    def __init__(self, log_dir: str):
        self.path = Path(log_dir) / "running.marker"

    def previous_run_crashed(self) -> bool:
        return self.path.exists()

    def set(self) -> None:
        # Written before the main loop starts: a full or read-only SD card must
        # not stop the device from starting (the only loss is that a crash of
        # this run is not said as "restarted" next time).
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.path.write_text(str(time.time()))
        except OSError as exc:
            log.warning("cannot write crash marker %s: %s", self.path, exc)

    def clear(self) -> None:
        try:
            self.path.unlink()
        except FileNotFoundError:
            pass
        except OSError as exc:
            log.warning("cannot remove crash marker %s: %s", self.path, exc)
