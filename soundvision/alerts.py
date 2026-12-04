"""Decides what the user hears. At most one thing is spoken at a time, ranked
by how soon the user could hit something.

Priorities (design document, "User interaction"):
  URGENT   collision likely in ~1-2 s   sharp tone + "stop", interrupts everything
  WARNING  obstacle in walking corridor beeps that speed up as it gets closer,
                                         panned to its side, plus a short phrase
  SYSTEM   device status                distinct tone + speech ("view blocked")
  INFO     useful context               calm speech ("traffic light appears red")

"Stop" is the only command ever given. "Path clear" is only said when the
sensors in use can vouch for it.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

from .config import Config
from .sensors.buttons import AHEAD_HOLD, AHEAD_PRESS, MODE_PRESS, SHUTDOWN
from .types import Alert, ModuleEvent, Obstacle, Priority, Scene, SystemStatus


@dataclass
class BeepState:
    interval_s: float
    pan: float


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


class AlertEngine:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.a = cfg.alerts
        self.quiet = False
        self.shutdown_requested = False
        self._last: Dict[str, float] = {}
        self._last_urgent_any = -1e9
        self._warn_key: Optional[str] = None
        self._warn_side: Optional[str] = None
        self._warn_rank: Optional[float] = None
        self._clear_since: Optional[float] = None
        self._had_warning = False
        self._last_alert: Optional[Alert] = None
        self._last_info_text: Dict[str, str] = {}

    # -- wording -------------------------------------------------------------
    def distance_words(self, o: Obstacle) -> str:
        d = o.forward_m
        if o.distance_is_max or d < self.a.very_close_m:
            return "very close"
        if self.a.distance_style == "metres":
            n = max(1, int(round(d)))
            return "about 1 metre" if n == 1 else f"about {n} metres"
        if d < self.a.near_m:
            return "near"
        return "far"

    def distance_rank(self, o: Obstacle) -> float:
        """Smaller = closer; changes only when the spoken distance changes."""
        words = self.distance_words(o)
        if self.a.distance_style == "metres" and words != "very close":
            return float(max(1, int(round(o.forward_m))))
        return {"very close": 0.0, "near": 1.0, "far": 2.0}.get(words, 0.0)

    @staticmethod
    def side_words(o: Obstacle) -> str:
        side = o.side
        if side == "behind":
            return "behind you"
        return "ahead" if side == "ahead" else f"ahead {side}"

    def describe(self, o: Obstacle, free_sides: Sequence[str] = ()) -> List[str]:
        frags = [o.label]
        if o.height_band == "head":
            frags.append("at head height")
        frags.append(self.side_words(o))
        frags.append(self.distance_words(o))
        space = self.space_hint(o, free_sides)
        if space:
            frags.append(space)
        return frags

    @staticmethod
    def space_hint(o: Obstacle, free_sides: Sequence[str]) -> Optional[str]:
        if not free_sides:
            return None
        if o.side == "left" and "right" in free_sides:
            return "space on right"
        if o.side == "right" and "left" in free_sides:
            return "space on left"
        if o.side == "ahead":
            prefer = "left" if o.lateral_m > 0 else "right"
            if prefer in free_sides:
                return f"space on {prefer}"
            other = "right" if prefer == "left" else "left"
            if other in free_sides:
                return f"space on {other}"
        return None

    @staticmethod
    def pan_for(o: Obstacle) -> float:
        return clamp(o.lateral_m / 1.0, -1.0, 1.0)

    # -- helpers ---------------------------------------------------------------
    def _ready(self, key: str, cooldown: float, now: float) -> bool:
        return now - self._last.get(key, -1e9) >= cooldown

    def _mark(self, key: str, now: float) -> None:
        self._last[key] = now

    def _emit(self, out: List[Alert], alert: Alert) -> None:
        out.append(alert)
        self._last_alert = alert

    # -- main update -----------------------------------------------------------
    def update(self, scene: Scene, status: SystemStatus, module_events: Sequence[ModuleEvent],
               now: float) -> Tuple[List[Alert], Optional[BeepState]]:
        out: List[Alert] = []
        front = [o for o in scene.obstacles if not o.behind]
        corridor = sorted((o for o in front if o.in_corridor), key=lambda o: o.forward_m)

        # 1. URGENT: collision likely within about 1-2 seconds
        for o in corridor:
            fast = o.closing_mps >= self.a.urgent_moving_mps
            close = o.forward_m <= self.a.urgent_distance_m and o.closing_mps > 0.2
            if o.ttc_s <= self.a.urgent_ttc_s and (fast or close):
                key = "urgent:" + o.key
                if self._ready(key, self.a.urgent_cooldown_s, now) and now - self._last_urgent_any > 1.0:
                    self._mark(key, now)
                    self._last_urgent_any = now
                    self._emit(out, Alert(Priority.URGENT, key, ["stop"], tone="urgent",
                                          pan=self.pan_for(o), interrupt=True, created=now))
                break

        # 2. WARNING: rear radar - something closing in from behind
        rc = self.cfg.radar
        for o in scene.obstacles:
            if o.behind and o.closing_mps >= rc.min_closing_mps and o.ttc_s <= rc.alert_ttc_s:
                if self._ready("rear", 4.0, now):
                    self._mark("rear", now)
                    self._emit(out, Alert(Priority.WARNING, "rear", ["approaching", "from behind"],
                                          tone="rear", pan=0.0, interrupt=True, created=now))
                break

        # 3. WARNING: nearest obstacle in the walking corridor
        warn_dist = self.a.quiet_warn_distance_m if self.quiet else self.a.warn_distance_m
        beep: Optional[BeepState] = None
        nearest = corridor[0] if corridor and corridor[0].forward_m <= warn_dist else None
        if nearest is not None:
            self._had_warning = True
            span = max(warn_dist - self.a.very_close_m, 0.1)
            frac = clamp((nearest.forward_m - self.a.very_close_m) / span, 0.0, 1.0)
            beep = BeepState(self.a.beep_fast_s + frac * (self.a.beep_slow_s - self.a.beep_fast_s),
                             self.pan_for(nearest))
            key = nearest.key
            rank = self.distance_rank(nearest)
            changed = key != self._warn_key or nearest.side != self._warn_side
            closer = (not changed and self._warn_rank is not None and rank < self._warn_rank)
            if changed or closer or self._ready("warn:" + key, self.a.warn_repeat_s, now):
                self._warn_key, self._warn_side, self._warn_rank = key, nearest.side, rank
                self._mark("warn:" + key, now)
                self._emit(out, Alert(Priority.WARNING, "warn:" + key,
                                      self.describe(nearest, scene.free_sides),
                                      tone=None, pan=self.pan_for(nearest), interrupt=True,
                                      created=now))
        else:
            self._warn_key = self._warn_side = self._warn_rank = None

        # 4. SYSTEM: device status ("fail loudly")
        for ev in status.events:
            cooldown = 1e9 if ev.key.startswith("battery") else self.a.system_cooldown_s
            if self._ready("sys:" + ev.key, cooldown, now):
                self._mark("sys:" + ev.key, now)
                self._emit(out, Alert(Priority.SYSTEM, "sys:" + ev.key, ev.fragments,
                                      tone="system", interrupt=False, created=now))

        # 5. INFO: traffic lights, steps, zebra crossings
        for ev in module_events:
            if self.quiet and ev.key != "traffic_light":
                continue
            text = " ".join(ev.fragments)
            same = self._last_info_text.get(ev.key) == text
            if same and not self._ready("info:" + ev.key, self.a.info_cooldown_s, now):
                continue
            self._last_info_text[ev.key] = text
            self._mark("info:" + ev.key, now)
            self._emit(out, Alert(ev.priority, "info:" + ev.key, ev.fragments,
                                  tone=ev.tone, created=now))

        # 6. "Path clear", only when confident and after a warning
        out.extend(self._path_clear(scene, status, corridor, now))
        return out, beep

    def _path_clear(self, scene: Scene, status: SystemStatus, corridor: List[Obstacle],
                    now: float) -> List[Alert]:
        blocking = [o for o in corridor if o.forward_m < self.a.clear_range_m]
        if blocking or not scene.clear_confident or not status.can_confirm_clear:
            self._clear_since = None
            return []
        if self._clear_since is None:
            self._clear_since = now
        if (self._had_warning and not self.quiet
                and now - self._clear_since >= self.a.clear_hold_s):
            self._had_warning = False
            return [Alert(Priority.INFO, "clear", ["path clear"], tone=None, created=now)]
        return []

    # -- buttons -----------------------------------------------------------------
    def on_button(self, event: str, scene: Optional[Scene], status: Optional[SystemStatus],
                  battery_pct: Optional[float], now: float) -> List[Alert]:
        if event == AHEAD_PRESS:
            return [Alert(Priority.WARNING, "button", self.whats_ahead(scene, status, now),
                          tone="click", interrupt=True, created=now)]
        if event == AHEAD_HOLD:
            pct = 0 if battery_pct is None else int(round(battery_pct / 5.0) * 5)
            return [Alert(Priority.WARNING, "button", ["battery estimate", f"{pct} percent"],
                          tone="click", interrupt=True, created=now)]
        if event == MODE_PRESS:
            self.quiet = not self.quiet
            return [Alert(Priority.WARNING, "button",
                          ["quiet mode on" if self.quiet else "quiet mode off"],
                          tone="click", interrupt=True, created=now)]
        if event == SHUTDOWN:
            self.shutdown_requested = True
            return [Alert(Priority.URGENT, "button", ["shutting down"], tone="system",
                          interrupt=True, created=now)]
        return []

    def whats_ahead(self, scene: Optional[Scene], status: Optional[SystemStatus],
                    now: float) -> List[str]:
        if status is not None and status.view_blocked:
            return ["view blocked"]
        if scene is not None:
            front = sorted((o for o in scene.obstacles if not o.behind and o.forward_m < 6.0),
                           key=lambda o: (not o.in_corridor, o.forward_m))
            if front:
                frags: List[str] = []
                for o in front[:2]:
                    frags.extend(self.describe(o, scene.free_sides if o is front[0] else ()))
                return frags
            if scene.clear_confident and status is not None and status.can_confirm_clear:
                return ["path clear"]
        if self._last_alert is not None and now - self._last_alert.created < 10.0:
            return list(self._last_alert.fragments)
        return ["nothing recognised ahead"]
