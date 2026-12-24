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
from .types import SIDE_BORDER_M, Alert, ModuleEvent, Obstacle, Priority, Scene, SystemStatus


# Typical walking pace, used to turn a fast mover's arrival time into a distance word.
WALK_PACE_MPS = 1.0


@dataclass
class BeepState:
    interval_s: float
    pan: float


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def side_with_hysteresis(lateral_m: float, prev: Optional[str], margin: float) -> str:
    """left / ahead / right for an object at lateral_m (+ = right). With the
    word said before (prev), keep it until the object is `margin` past the
    border, so jitter on the border doesn't flip it."""
    b = SIDE_BORDER_M
    raw = "left" if lateral_m < -b else ("right" if lateral_m > b else "ahead")
    if prev is None or prev == raw or prev not in ("left", "ahead", "right"):
        return raw
    if prev == "ahead":
        return raw if abs(lateral_m) > b + margin else "ahead"
    if prev == "left":
        if lateral_m > b + margin:
            return "right"
        return "left" if lateral_m < -b + margin else "ahead"
    if lateral_m < -b - margin:                 # prev == "right"
        return "left"
    return "right" if lateral_m > b - margin else "ahead"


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
        self._warn_seen = -1e9                  # last time a warning obstacle was present
        self._last_beep: Optional[BeepState] = None
        self._announced: Dict[str, Tuple[float, float]] = {}  # label|side -> (time, rank)
        self._track_said: Dict[str, Tuple[float, float]] = {}  # track -> (time, rank)
        self._urgent_said: Dict[str, Tuple[float, float]] = {}  # track -> (time, distance)
        self._sides: Dict[str, Tuple[str, float]] = {}  # track -> (spoken side, last seen)
        self._clear_since: Optional[float] = None
        self._had_warning = False
        self._last_alert: Optional[Alert] = None
        self._last_info_text: Dict[str, str] = {}

    # -- wording -------------------------------------------------------------
    def urgent_distance(self, o: Obstacle) -> float:
        """How close something closing in may come before "stop" (with ttc below
        urgent_ttc_s). urgent_distance_m, except for something the camera
        tracks in the path (a person, a bicycle) closing faster than
        urgent_blend_from_mps: then it grows smoothly toward closing x
        urgent_ttc_s, reached at urgent_moving_mps. Without this, a person
        walking toward the user at 1.79 m/s combined got "stop" only at 0.8 m
        (0.45 s before contact) and at 1.8 m/s at 2.7 m. Ultrasonic echoes
        keep urgent_distance_m: their direction is unknown, and a post beside
        the path echoes from about 0.9 m."""
        a = self.a
        lo = a.urgent_blend_from_mps
        if o.source != "camera" or o.closing_mps <= lo or a.urgent_moving_mps <= lo:
            return a.urgent_distance_m
        k = clamp((o.closing_mps - lo) / (a.urgent_moving_mps - lo), 0.0, 1.0)
        far = max(a.urgent_distance_m, o.closing_mps * a.urgent_ttc_s)
        return a.urgent_distance_m + k * (far - a.urgent_distance_m)

    def distance_words(self, o: Obstacle) -> str:
        d = o.forward_m
        if self.a.distance_style != "metres" and o.closing_mps >= self.a.urgent_moving_mps \
                and o.ttc_s != float("inf"):
            # A fast mover is described by how soon it arrives, as if it were at
            # walking pace: a bicycle 2.5 m away at 5 m/s is "very close", not "far".
            d = min(d, o.ttc_s * WALK_PACE_MPS)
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

    def spoken_side(self, o: Obstacle) -> str:
        """left / ahead / right with hysteresis: a tracked object keeps its side
        word until it is side_hysteresis_m past the border."""
        if o.behind:
            return "behind"
        prev = self._sides.get(o.key)
        return side_with_hysteresis(o.lateral_m, prev[0] if prev else None, self.a.side_hysteresis_m)

    def side_words(self, o: Obstacle) -> str:
        side = self.spoken_side(o)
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

    def space_hint(self, o: Obstacle, free_sides: Sequence[str]) -> Optional[str]:
        if not free_sides:
            return None
        side = self.spoken_side(o)
        if side == "left" and "right" in free_sides:
            return "space on right"
        if side == "right" and "left" in free_sides:
            return "space on left"
        if side == "ahead":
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
    def _forget_old(self, now: float, keep_s: float = 60.0) -> None:
        """Forget tracks not seen or said for a minute (the dicts stay small)."""
        for d in (self._sides, self._track_said, self._urgent_said):
            if len(d) > 64:
                for k in [k for k, v in d.items() if now - v[1 if d is self._sides else 0] > keep_s]:
                    del d[k]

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
        for o in front:
            self._sides[o.key] = (self.spoken_side(o), now)
        self._forget_old(now)

        # 1. URGENT: collision likely within about 1-2 seconds
        stop_hw = self.cfg.corridor.stop_half_width_m
        for o in corridor:
            if o.clearance_m is not None and o.clearance_m >= stop_hw:
                continue        # beside the path (a post, a door frame): a warning, never "stop"
            if not o.closing_confirmed and o.forward_m > self.a.urgent_distance_m:
                continue        # a new camera track's closing speed: not yet trusted for "stop"
            fast = o.closing_mps >= self.a.urgent_moving_mps
            close = o.forward_m <= self.urgent_distance(o) and o.closing_mps > 0.2
            if o.ttc_s <= self.a.urgent_ttc_s and (fast or close):
                key = "urgent:" + o.key
                # The same object again, no closer than at its last "stop": a
                # wobbling distance estimate, not a new danger.
                last = self._urgent_said.get(o.key)
                same_again = (last is not None and now - last[0] < self.a.urgent_repeat_s
                              and o.forward_m > last[1] - self.a.urgent_closer_m)
                # one "stop" is enough: no second one for a few seconds, whatever triggered it
                if not same_again and self._ready(key, self.a.urgent_cooldown_s, now) and \
                        now - self._last_urgent_any >= self.a.urgent_cooldown_s:
                    self._mark(key, now)
                    self._last_urgent_any = now
                    self._urgent_said[o.key] = (now, o.forward_m)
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

        # 3. WARNING: nearest obstacle in the walking corridor.
        # Hysteresis stops jitter at the edge switching beeps on and off: a
        # warning starts inside warn_dist, ends only beyond warn_dist + 0.5 m,
        # and survives a detector miss of up to 0.6 s.
        warn_dist = self.a.quiet_warn_distance_m if self.quiet else self.a.warn_distance_m
        active = self._warn_key is not None
        limit = warn_dist + (0.5 if active else 0.0)
        beep: Optional[BeepState] = None
        nearest = corridor[0] if corridor and corridor[0].forward_m <= limit else None
        if nearest is not None:
            self._had_warning = True
            self._warn_seen = now
            span = max(warn_dist - self.a.very_close_m, 0.1)
            frac = clamp((nearest.forward_m - self.a.very_close_m) / span, 0.0, 1.0)
            beep = BeepState(self.a.beep_fast_s + frac * (self.a.beep_slow_s - self.a.beep_fast_s),
                             self.pan_for(nearest))
            self._last_beep = beep
            side = self.spoken_side(nearest)
            self._warn_key, self._warn_side = nearest.key, side
            # Not again within warn_repeat_s for the same object (by track, so
            # a side word that changes doesn't make it new), nor for the same
            # words (a re-detected person gets a new track but sounds the same).
            # Sooner only when it comes into a closer distance band.
            say_key = f"{nearest.label}|{side}"
            rank = self.distance_rank(nearest)
            by_words = self._announced.get(say_key)
            by_track = self._track_said.get(nearest.key)

            def fresh(last):
                return last is None or now - last[0] >= self.a.warn_repeat_s
            if by_track is not None:
                closer = rank < by_track[1]
            else:
                closer = by_words is not None and rank < by_words[1]
            if (fresh(by_words) and fresh(by_track)) or closer:
                self._announced[say_key] = (now, rank)
                self._track_said[nearest.key] = (now, rank)
                self._warn_rank = rank
                self._emit(out, Alert(Priority.WARNING, "warn:" + nearest.key,
                                      self.describe(nearest, scene.free_sides),
                                      tone=None, pan=self.pan_for(nearest), interrupt=True,
                                      created=now))
        elif active and now - self._warn_seen <= 0.6:
            beep = self._last_beep          # brief detector miss: keep beeping
        else:
            self._warn_key = self._warn_side = self._warn_rank = None
            self._last_beep = None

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
