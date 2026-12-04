"""Background thread that feeds bytes from a serial port into a parser."""
from __future__ import annotations

import logging
import threading
import time
from typing import Callable, Optional

log = logging.getLogger(__name__)


class SerialReader:
    def __init__(self, port: str, baudrate: int, on_bytes: Callable[[bytes], None],
                 name: str = "serial"):
        self.port = port
        self.baudrate = baudrate
        self.on_bytes = on_bytes
        self.name = name
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self.error: Optional[str] = None
        self._ser = None

    def start(self) -> "SerialReader":
        import serial  # pip install pyserial

        self._ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
        self._running = True
        self._thread = threading.Thread(target=self._loop, name=self.name, daemon=True)
        self._thread.start()
        log.info("%s reading %s at %d baud", self.name, self.port, self.baudrate)
        return self

    def _loop(self) -> None:
        while self._running:
            try:
                data = self._ser.read(self._ser.in_waiting or 1)
            except Exception as exc:
                self.error = str(exc)
                log.warning("%s read error: %s", self.name, exc)
                time.sleep(0.5)
                continue
            if data:
                try:
                    self.on_bytes(data)
                except Exception:
                    log.exception("%s parser error", self.name)

    def write(self, data: bytes) -> None:
        if self._ser:
            self._ser.write(data)

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
