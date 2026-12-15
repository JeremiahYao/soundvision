"""The two shaped buttons.

Round button ("what's ahead"): press = repeat what's ahead; hold = battery estimate.
Square button ("mode"):        press = quiet mode on/off; hold 3 s = shut down.

Button presses are put in a queue that the main loop reads, so all speech is
decided in one place.
"""
from __future__ import annotations

import logging
import queue
import time
from typing import List, Optional

from ..config import ButtonConfig

log = logging.getLogger(__name__)

AHEAD_PRESS = "ahead_press"
AHEAD_HOLD = "ahead_hold"
MODE_PRESS = "mode_press"
MODE_HOLD = "mode_hold"
SHUTDOWN = "shutdown"


class ButtonEvents:
    def __init__(self):
        self._q: "queue.Queue[str]" = queue.Queue()

    def put(self, event: str) -> None:
        self._q.put(event)

    def drain(self) -> List[str]:
        out = []
        while True:
            try:
                out.append(self._q.get_nowait())
            except queue.Empty:
                return out


class GpioButtons:
    """Real buttons wired between a GPIO pin and GND (internal pull-ups)."""

    def __init__(self, cfg: ButtonConfig, events: ButtonEvents):
        self.cfg = cfg
        self.events = events
        self._held = {}
        self._buttons = []

    def start(self) -> "GpioButtons":
        from gpiozero import Button  # sudo apt install python3-gpiozero

        ahead = Button(self.cfg.ahead_pin, pull_up=True, bounce_time=0.05,
                       hold_time=self.cfg.hold_s)
        mode = Button(self.cfg.mode_pin, pull_up=True, bounce_time=0.05,
                      hold_time=self.cfg.hold_s)
        self._wire(ahead, AHEAD_PRESS, AHEAD_HOLD)
        self._wire(mode, MODE_PRESS, MODE_HOLD, shutdown_after=self.cfg.shutdown_hold_s)
        self._buttons = [ahead, mode]
        log.info("buttons on GPIO %d (ahead) and %d (mode)", self.cfg.ahead_pin, self.cfg.mode_pin)
        return self

    def _wire(self, button, press_event: str, hold_event: str,
              shutdown_after: Optional[float] = None) -> None:
        key = id(button)

        def pressed():
            self._held[key] = (time.monotonic(), False)

        def held():
            start, _ = self._held.get(key, (time.monotonic(), False))
            self._held[key] = (start, True)
            if shutdown_after is None:
                self.events.put(hold_event)
                return
            # Mode button: keep holding to shut down; letting go earlier counts
            # as a normal press.
            while button.is_pressed:
                if time.monotonic() - start >= shutdown_after:
                    self.events.put(SHUTDOWN)
                    return
                time.sleep(0.05)
            self.events.put(press_event)

        def released():
            _, was_held = self._held.pop(key, (0.0, False))
            if not was_held:
                self.events.put(press_event)

        button.when_pressed = pressed
        button.when_held = held
        button.when_released = released

    def stop(self) -> None:
        for b in self._buttons:
            try:
                b.close()
            except Exception:
                pass


# Keys for the laptop HUD window (cv2.waitKey codes).
KEY_EVENTS = {
    ord("w"): AHEAD_PRESS,
    ord("b"): AHEAD_HOLD,
    ord("m"): MODE_PRESS,
}
