"""Turns tracked detections and sensor readings into a list of obstacles.

For each obstacle we work out:
  * distance (forward) and side (lateral) in metres
  * whether it is in, or will cross into, the walking corridor
  * height band: low / body / head
  * closing speed and time to collision (TTC = distance / closing speed)
"""
from __future__ import annotations

import logging
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .config import Config
from .depth import DepthPipeline, DepthResult
from .geometry import GroundModel
from .tracker import Track, fit_slope
from .types import SPOKEN_LABELS, TRAFFIC_LIGHT_ID, Obstacle, Pose, Scene

# A box-size fit can say contact is already due (0 s): Track.size_ttc_now returns
# 0.0 when its fitted line is at or below zero at the latest box, e.g. when a
# small box suddenly becomes a big one. Dividing by that crashed the pipeline on
# the Pi (ZeroDivisionError in camera_obstacles, 25 Dec 2026). The time to
# contact stays 0, so the rule still treats it as due now.
MIN_TTC_S = 0.05

# The box height is a clue to the closing speed only for a box at least this
# share of the picture high (96 px of 640: a person about 4.8 m away).
SIZE_CLUE_MIN_H = 0.15

log = logging.getLogger(__name__)

# A camera obstacle and an ultrasonic/depth reading closer than this are the same thing.
ECHO_NOISE_M = 0.06    # readings of one thing vary about this much (accuracy, chest bob)
MERGE_DISTANCE_M = 0.7


class SceneBuilder:
    def __init__(self, cfg: Config, ground: GroundModel, frame_size: Tuple[int, int]):
        self.cfg = cfg
        self.ground = ground
        self.H, self.W = frame_size
        self._us_history: List[Tuple[float, float]] = []
        # Readings of the same echo over the last few seconds, to work out the
        # walking speed toward it (see _echo_speed).
        self._us_long: List[Tuple[float, float]] = []
        # Range and beam top-edge angle where the last echo was lost, the
        # camera's verdict on it (exitcheck.py) and the newest picture.
        self._us_exit: Optional[Tuple[float, float]] = None
        self.exit_verdict = None
        self.frame = None
        # Last ultrasonic obstacle (time, metres, closing speed), kept for a short
        # time after it leaves the beam: see ultrasonic_obstacles().
        self._us_last: Optional[Tuple[float, float, float]] = None
        # When the newest reading arrived (each reading is used once), the raw
        # reading itself, and whether the tracked echo has been lost (held).
        self._us_reading_t: Optional[float] = None
        self._us_raw: Optional[Tuple[float, float]] = None
        self._us_holding = False
        self._us_seen_t: Optional[float] = None     # newest reading time used (all readings)
        self._frame_t: Optional[float] = None       # when the picture in self.frame was taken
        self._us_track: Optional[Tuple[float, float, float]] = None   # last tracked reading, its closing
        self._depth_history: List[Tuple[float, float]] = []

    # -- camera objects ----------------------------------------------------
    def _track_position(self, tr: Track, depth: Optional[DepthResult],
                        depth_pipe: Optional[DepthPipeline]) -> Optional[Tuple[float, float, bool]]:
        x1, y1, x2, y2 = tr.det.box
        cu = (x1 + x2) / 2.0
        cut_off = y2 >= self.H - 3
        if depth is not None and depth.valid and depth_pipe is not None:
            pos = depth_pipe.box_distance(depth, tr.det, (self.H, self.W), self.ground)
            if pos is not None and pos[0] > 0.2:
                return pos[0], pos[1], False
        # Feet below the picture: the bottom row is as far as they can be (a
        # row below it is a ray that meets the ground behind them, < 0 m).
        fwd, lat, ok = self.ground.ground_point(cu, min(y2, self.H - 1.0))
        if not bool(ok) or not math.isfinite(float(fwd)) or float(fwd) <= 0.0:
            return None
        return float(fwd), float(lat), bool(cut_off)

    def _height_band(self, tr: Track, forward: float) -> str:
        if forward <= 0.1:
            return "body"
        x1, y1, x2, y2 = tr.det.box
        cu = (x1 + x2) / 2.0
        top_h = float(self.ground.height_at(cu, y1, forward))
        bottom_h = float(self.ground.height_at(cu, y2, forward))
        if bottom_h > 1.0:
            return "head"
        if top_h < 0.6:
            return "low"
        return "body"

    def camera_obstacles(self, tracks: Sequence[Track], now: float,
                         depth: Optional[DepthResult] = None,
                         depth_pipe: Optional[DepthPipeline] = None) -> List[Obstacle]:
        cc = self.cfg.corridor
        out = []
        for tr in tracks:
            if tr.class_id == TRAFFIC_LIGHT_ID or tr.class_id not in SPOKEN_LABELS:
                continue
            bx1, by1, bx2, by2 = tr.det.box
            if not all(math.isfinite(v) for v in tr.det.box) or bx2 <= bx1 or by2 <= by1:
                continue          # a broken box (NaN, upside down, no area): nothing to measure
            if by1 <= 3 or by2 >= self.H - 3:
                tr.clear_sizes()          # cut off at the top or bottom: not its size
            else:
                foot, _, ok = self.ground.ground_point((bx1 + bx2) / 2.0, by2)
                foot = float(foot)
                tr.add_size(now, by2 - by1, foot if bool(ok) and math.isfinite(foot) else None)
            if tr.hits < 2:
                continue  # ignore one-frame flickers
            pos = self._track_position(tr, depth, depth_pipe)
            if pos is None:
                continue
            fwd_raw, lat_raw, is_max = pos
            if fwd_raw > cc.max_range_m + 3.0:
                continue
            x1, _, x2, _ = tr.det.box
            if x1 <= 3 or x2 >= self.W - 3:
                # Cut off by the side of the picture: the box grows as more of the
                # thing comes into view, not because it is getting closer, so it
                # must not feed the looming estimate. Start afresh once it is whole.
                tr.widths.clear()
            else:
                tr.add_width(now, x2 - x1)
            if is_max and tr.history:
                # feet out of view: keep the last measured distance trend instead
                fwd_raw = min(fwd_raw, tr.history[-1][1])
            fwd, lat = tr.add_position(now, fwd_raw, lat_raw)
            closing = tr.closing_speed()
            # The foot point's distance wobbles (+-0.3 m at 4 m) and its
            # bottom edge jumps (a real camera): a person standing 2.6-4 m
            # ahead of someone walking at 1.2 m/s read 1.9-3.2 m/s, and "stop"
            # came 2-3 s early. The box height is a second, independent clue:
            # take the mean of the two. (Close up, where the foot point lags,
            # _near_size_ttc below still takes the height alone when that is
            # sooner.) Only for a box big enough for its height to be precise:
            # at 6 m a person's box is 60-80 px, and the wobble alone made its
            # height say 10 m/s.
            size_closing = tr.size_closing_speed(fwd)
            if size_closing is not None and by2 - by1 >= SIZE_CLUE_MIN_H * self.H:
                closing = 0.5 * (closing + size_closing)
            lat_speed = tr.lateral_speed()
            z = max(fwd, 0.3)
            half_w = 0.5 * (x2 - x1) / self.ground.cam.fx * z
            in_now = abs(lat) - half_w < cc.half_width_m and fwd < cc.max_range_m
            ttc = fwd / closing if closing > 0.1 else float("inf")
            loom = tr.looming_ttc()
            span = tr.span()
            if loom < ttc:
                # growing box: trust the looming estimate (no distance needed)
                ttc = loom
                closing = max(closing, fwd / max(loom, MIN_TTC_S))
                span = tr.widths[-1][0] - tr.widths[0][0]
            grow = self._near_size_ttc(tr, fwd)
            if grow < ttc:
                # close and its box height growing fast: trust that (see below)
                ttc = grow
                closing = max(closing, fwd / max(grow, MIN_TTC_S))
                span = tr.sizes[-1][0] - tr.sizes[0][0]
            confirmed = self._closing_confirmed(tr, span, fwd)
            will_cross = False
            if closing > 0.1 and ttc < 4.0:
                lat_at = lat + lat_speed * ttc
                will_cross = abs(lat_at) - half_w < cc.half_width_m + 0.2
                # Crossing the walking line before contact, within the "stop"
                # time, is coming into the path too, even if at this speed it
                # would be past it by then: someone stepping out of a doorway
                # stops in the path. Their measured side lags 0.2-0.3 m behind
                # (a frame late, smoothed), which made "beside the path, never
                # stop" hold back their "stop" (docs/sudden_appear_progress.md).
                if lat * lat_at < 0.0 and ttc <= self.cfg.alerts.urgent_ttc_s:
                    will_cross = True
            out.append(Obstacle(
                source="camera", label=SPOKEN_LABELS[tr.class_id], forward_m=fwd,
                lateral_m=lat, in_corridor=bool(in_now or will_cross),
                height_band=self._height_band(tr, fwd), closing_mps=closing, ttc_s=ttc,
                track_id=tr.id, class_id=tr.class_id, distance_is_max=is_max,
                clearance_m=0.0 if will_cross else max(0.0, abs(lat) - half_w),
                closing_confirmed=confirmed))
        return out

    def _closing_confirmed(self, tr: Track, span: float, fwd: float) -> bool:
        """May this track's closing speed say "stop"? Only once it is measured
        over alerts.camera_stop_min_history_s: a new track's first few
        distances of something far away jump by +-0.5 m and can look like
        5 m/s (a "stop" for a person standing 7 m ahead). Sooner when the box
        has been growing steadily since the track began, as fast as something
        reaching the user within 2 x urgent_ttc_s: a bicycle riding at the
        user is tracked from far away, before it has a distance, and its box
        grows fast; a person standing ahead's box hardly grows. The alert
        engine still says "stop" at once for anything within
        urgent_distance_m (alerts.py).

        At once, from the first three boxes, for something close and coming
        fast: within the distance where the rule says "stop" for something
        closing at urgent_moving_mps (1.8 x 1.5 = 2.7 m), and with its box
        growing that fast too. There the box is big (about 200 px for a person
        at 2 m) and its distance precise, so a few frames are enough, and
        waiting would make a real "stop" late: someone stepping out of a
        doorway 2.5 m ahead and walking at the user is 0.8 s from contact.
        The false "stop"s this rule is for all came from small boxes 5.9-8.2 m
        away."""
        a = self.cfg.alerts
        need = a.camera_stop_min_history_s
        if need <= 0.0 or span >= need - 1e-6:
            return True
        quick = 2.0 * a.urgent_ttc_s
        if tr.size_ttc(need) <= quick:
            return True
        return self._near_size_ttc(tr, fwd) <= quick

    def _near_size_ttc(self, tr: Track, fwd: float) -> float:
        """Time to contact from the growth of the box height, for something
        close: within urgent_moving_mps x urgent_ttc_s (2.7 m), where the rule
        says "stop" for something closing at urgent_moving_mps. inf beyond.
        There the box is big, so three boxes are enough, while the distance
        from the box's foot point can lag: someone stepping out of a doorway
        and walking at the user reads 1.1-1.3 m/s for their first frames
        instead of 1.8, and a box width that changes as they turn into the
        path makes the looming estimate useless. (Track.size_ttc_now: from a
        straight line through 1 / height, which doesn't lag.) Far away the box is small and
        its height too noisy for this (the false "stop"s that
        camera_stop_min_history_s is for came from boxes of 55-80 px)."""
        if fwd > self._near_m():
            return float("inf")
        return tr.size_ttc_now()

    def _near_m(self) -> float:
        """Where the rule says "stop" for something closing at urgent_moving_mps
        (1.8 x 1.5 = 2.7 m): the near range of _near_size_ttc."""
        a = self.cfg.alerts
        return a.urgent_moving_mps * a.urgent_ttc_s

    # -- ultrasonic ----------------------------------------------------------
    def ultrasonic_obstacle(self, metres: Optional[float], now: float,
                            reading_t: Optional[float] = None) -> Optional[Obstacle]:
        """The obstacle the ultrasonic sensor sees now, or None.

        reading_t is when the reading arrived. A reading is added to the
        history once; on later frames it is only moved on to `now` at the
        closing speed, so an old reading never looks like the thing standing
        still. Without reading_t every call counts as a new reading."""
        if metres is None:
            self._us_history = [p for p in self._us_history if now - p[0] < 0.3]
            return None
        t = now if reading_t is None else reading_t
        if reading_t is None or reading_t != self._us_reading_t:
            self._us_reading_t = reading_t
            self._us_raw = (t, metres)
            self._us_history.append((t, metres))
            if self._us_long and abs(metres - self._us_long[-1][1]) > 0.5:
                self._us_long = []                     # a different echo
            self._us_long.append((t, metres))
        self._us_history = [p for p in self._us_history if now - p[0] <= 0.8]
        self._us_long = [p for p in self._us_long if now - p[0] <= 3.0]
        slope = fit_slope(self._us_history)
        if slope is None and len(self._us_history) == 2:
            # Only two readings so far (something seen only briefly, like an
            # awning just above head height): their difference is the best guess.
            (t0, r0), (t1, r1) = self._us_history
            slope = (r1 - r0) / (t1 - t0) if t1 - t0 >= 0.05 else None
        closing = -slope if slope is not None else 0.0
        fwd = max(0.05, metres - max(closing, 0.0) * (now - t))
        ttc = fwd / closing if closing > 0.1 else float("inf")
        return Obstacle(source="ultrasonic", label="obstacle", forward_m=fwd, lateral_m=0.0,
                        in_corridor=True, height_band="body", closing_mps=closing, ttc_s=ttc)

    def _echo_speed(self) -> Optional[float]:
        """Walking speed toward the echo. The sensor measures the straight-line
        distance r to the object, which shrinks more slowly than the distance
        walked when the object is off to one side or above (r^2 = d^2 + c^2,
        c = how far off the walking line). Fitting r^2 against time with a
        parabola gives the walking speed whatever c is."""
        pts = self._us_long
        if len(pts) < 8 or pts[-1][0] - pts[0][0] < 1.0:
            return None
        t0 = pts[-1][0]
        ts = np.array([p[0] - t0 for p in pts])
        r2 = np.array([p[1] for p in pts]) ** 2
        a = float(np.polyfit(ts, r2, 2)[0])
        if a <= 0:
            return None
        v = math.sqrt(a)
        uc = self.cfg.ultrasonic
        return v if uc.hold_min_mps <= v <= uc.hold_max_mps else None

    def ultrasonic_obstacles(self, metres: Optional[float], now: float,
                             clear_to_m: Optional[float] = None,
                             pose: Optional[Pose] = None,
                             reading_t: Optional[float] = None) -> List[Obstacle]:
        """The ultrasonic obstacle, plus one that has just left the beam.

        The beam is a cone: walking toward something at forehead height (an
        awning, a low sign), the top edge of the beam passes under it at about
        1 m and the reading falls back to the ground echo, just before the
        user walks into it. So an obstacle that was closing in when it was
        lost is kept for up to ultrasonic.hold_s, moved closer at the speed it
        was closing (for something standing still: the walking speed). Anything
        the sensor reports closer than the ground echo (about 1.7 m) is low
        enough to hit a 1.70 m user's head.

        The sensor can't tell whether the echo left through the top of the
        beam (an awning) or its side (a post up to about 1 m beside the path,
        a door frame). Two things drop the hold for a side exit:
        * the camera picture shows a post standing where one would leave the
          side of the beam, and no awning edge where one would leave the top
          (exitcheck.py, ultrasonic.exit_check);
        * with the depth model on (`clear_to_m`, how far the depth map sees the
          body-width corridor clear), the depth map sees nothing there, as long
          as the camera can see up to head height at that distance.
        When neither is sure, the hold stays: a needless "stop" rather than none.

        The echo counts as lost when the reading is the ground echo (None),
        when no new reading has come for ultrasonic.lost_after_s, or when the
        new echo is more than ultrasonic.exit_jump_m further away than the
        tracked one should be (it left while something further on, such as a
        lamp post beside a sign, still echoes). The hold starts at once; the
        camera check runs in the same frame.

        A held obstacle starts where something leaving through the top of the
        beam would be (forward = range x cos of the beam's top-edge angle) and
        moves closer at the walking speed from _echo_speed()."""
        uc = self.cfg.ultrasonic
        if metres is not None and reading_t is not None and now - reading_t > uc.lost_after_s:
            metres = None                      # readings stopped: no echo came back
        new = metres is not None and (reading_t is None or reading_t != self._us_reading_t)
        out: List[Obstacle] = []
        us = self.ultrasonic_obstacle(metres, now, reading_t)
        coast = self._coasted(now)
        if (coast is not None and clear_to_m is not None and clear_to_m > coast.forward_m + 0.5
                and self._head_in_view(coast.forward_m)):
            coast, self._us_last = None, None
        if us is not None:
            out.append(us)
            further = 0.0
            if coast is not None and new and self._us_track is not None:
                # compared with where the tracked echo itself would be by now, at
                # its own closing speed (not the hold's walking speed: a slow
                # walker would otherwise seem to fall behind and trigger a hold)
                t0, r0, c0 = self._us_track
                further = metres - (r0 - c0 * (self._us_raw[0] - t0))
            if coast is not None and (further > uc.exit_jump_m or (self._us_holding and not new)):
                # the tracked thing has left the beam; something further on still echoes
                if self._hold(pose, now, echo_continues=True):
                    out.append(coast)
            elif coast is not None and new and further > ECHO_NOISE_M and not self._us_holding:
                # a bit further than the tracked thing should be: it may be leaving
                # the beam while something just beyond it (a tree trunk beside a
                # branch) takes over the echo. Keep predicting the nearer one.
                pass
            elif new:
                self._track(us, now, pose, coast)
        elif coast is not None:
            if self._hold(pose, now):
                out.append(coast)
        else:
            self._us_last, self._us_holding = None, False
        return out

    def _track(self, us: Obstacle, now: float, pose: Optional[Pose], coast: Optional[Obstacle]) -> None:
        """A new reading of the tracked echo: where it is and how fast it closes,
        ready to be held if it is lost."""
        uc = self.cfg.ultrasonic
        speed = us.closing_mps if uc.hold_min_mps <= us.closing_mps <= uc.hold_max_mps else 0.0
        top_edge = 0.0
        if pose is not None:
            top_edge = max(0.0, math.radians(uc.half_beam_deg)
                           - (pose.pitch_rad + math.radians(uc.mount_pitch_deg)))
        if speed > 0.0:
            # The range to something near the top edge of the beam shrinks
            # cos(angle) times slower than the user walks toward it.
            walk = self._echo_speed()
            speed = max(speed / math.cos(top_edge), walk or 0.0, uc.hold_min_walk_mps)
        if speed <= 0.0 and coast is not None:
            speed = coast.closing_mps      # keep the speed through a noisy reading
        t, r = self._us_raw if self._us_raw is not None else (now, us.forward_m)
        self._us_track = (t, r, max(us.closing_mps, 0.0))
        self._us_last = (t, r * math.cos(top_edge), speed) if speed > 0.0 else None
        self._us_exit = (r, top_edge)
        self._us_holding = False
        self.exit_verdict = None

    def _hold(self, pose: Optional[Pose], now: Optional[float] = None,
              echo_continues: bool = False) -> bool:
        """The tracked echo has been lost: keep it as a held obstacle, unless
        the camera shows it left through the side of the beam (a post beside
        the path). The camera is asked once per lost echo. Not when an echo
        continues from something just further on: a post the camera finds
        beside the path may well be that thing (a lamp post beside a hanging
        sign), still in the beam, so it can't show what left."""
        if not self._us_holding:
            self._us_holding = True
            self.exit_verdict = None
            if self._us_exit is not None and not echo_continues:
                self.exit_verdict = self._check_exit(pose, now)
        if self.exit_verdict is not None and self.exit_verdict.side:
            self._us_last = None
            return False
        return True

    def _check_exit(self, pose: Optional[Pose], now: Optional[float] = None):
        """Ask the camera whether the echo left through the side of the beam
        (exitcheck.py). Only in the moment the echo is lost; cheap (two small
        edge checks on a half-size picture). `now` is when the echo was lost:
        an earlier reading in this frame (see build) is a little older than the
        picture, and the user has walked on since."""
        uc = self.cfg.ultrasonic
        if not uc.exit_check or self.frame is None or pose is None:
            return None
        from .exitcheck import classify_exit
        r, top_edge = self._us_exit
        h = self.cfg.mount.camera_height_m - uc.below_camera_m
        walked = 0.0
        if now is not None and self._frame_t is not None and self._us_last is not None:
            walked = self._us_last[2] * max(0.0, self._frame_t - now)
        try:
            v = classify_exit(self.frame, self.ground, r, h, top_edge, walked_m=walked)
        except Exception as exc:                # never lose a warning to this check
            log.warning("exit check failed: %s", exc)
            return None
        log.debug("ultrasonic echo lost at %.2f m: %s (post %.2f, awning %.2f)", r, v.reason,
                  v.post_support, v.awning_support)
        return v

    def _head_in_view(self, forward_m: float) -> bool:
        """Can the camera (and so the depth map) see the whole height a held
        obstacle could be at? Close up, an awning above the head is out of the
        top of the picture, where the depth map can't vouch for anything.
        Checked up to 10 cm above the head (a held obstacle any higher would
        not be hit)."""
        top = self.cfg.mount.user_height_m + 0.10
        _, v, ok = self.ground.project([forward_m], [0.0], [top])
        return bool(ok[0]) and float(v[0]) >= 0.0

    def _coasted(self, now: float) -> Optional[Obstacle]:
        """The last closing ultrasonic obstacle, moved to where it should be now."""
        if self._us_last is None:
            return None
        t0, d0, speed = self._us_last
        dt = now - t0
        d = d0 - speed * dt
        if dt > self.cfg.ultrasonic.hold_s or d < 0.1:
            self._us_last = None
            return None
        return Obstacle(source="ultrasonic", label="obstacle", forward_m=d, lateral_m=0.0,
                        in_corridor=True, height_band="body", closing_mps=speed,
                        ttc_s=d / speed, held=True)

    # -- depth ---------------------------------------------------------------
    def depth_closing(self, obs: Obstacle, now: float) -> None:
        """Give the depth map's corridor obstacle a closing speed and time to
        collision, so it can lead to "stop" like a camera or ultrasonic one.
        A jump of more than MERGE_DISTANCE_M is taken as a different thing."""
        hist = self._depth_history
        if hist and (now - hist[-1][0] > 0.5 or abs(obs.forward_m - hist[-1][1]) > MERGE_DISTANCE_M):
            hist.clear()
        hist.append((now, obs.forward_m))
        self._depth_history = hist = [p for p in hist if now - p[0] <= 0.8]
        if len(hist) < 5 or hist[-1][0] - hist[0][0] < 0.4:
            return          # too little history: two noisy frames once gave a "stop" at 2.8 m
        slope = fit_slope(hist)
        closing = -slope if slope is not None else 0.0
        if closing > 0.1:
            obs.closing_mps = closing
            obs.ttc_s = obs.forward_m / closing

    # -- everything together ----------------------------------------------------
    def build(self, now: float, pose: Pose, tracks: Sequence[Track],
              depth: Optional[DepthResult], depth_pipe: Optional[DepthPipeline],
              ultrasonic_m: Optional[float], ultrasonic_working: bool,
              radar_obstacles: Sequence[Obstacle],
              ultrasonic_t: Optional[float] = None,
              ultrasonic_earlier: Sequence[Tuple[float, Optional[float]]] = (),
              ultrasonic_too_close: bool = False) -> Scene:
        """ultrasonic_earlier: (time, metres or None) of the readings that came
        since the previous frame before the newest one (ultrasonic_m at
        ultrasonic_t). Each goes through the same tracking at its own time, as
        if a frame had come then, so the distance history and the closing speed
        get every reading: below 10 fps the sensor sends more than one a frame.
        ultrasonic_too_close: the newest reading is nearer than ultrasonic.min_m
        (Ultrasonic.too_close): something is right in front, so never "path clear"."""
        obstacles = self.camera_obstacles(tracks, now, depth, depth_pipe)
        depth_ok = depth is not None and depth.valid
        self._frame_t = now

        clear_to = depth.body_clear_to_m if depth_ok else None
        for t, m in sorted(ultrasonic_earlier, key=lambda r: r[0]):
            if self._us_seen_t is not None and t <= self._us_seen_t:
                continue                         # already used, or out of order
            if ultrasonic_t is not None and t >= ultrasonic_t:
                continue                         # the newest is used below
            self.ultrasonic_obstacles(m, t, clear_to, pose, t)
            self._us_seen_t = t
        if ultrasonic_t is not None:
            self._us_seen_t = ultrasonic_t if self._us_seen_t is None else max(self._us_seen_t, ultrasonic_t)
        for us in self.ultrasonic_obstacles(ultrasonic_m, now, clear_to, pose, ultrasonic_t):
            # A held echo stays an obstacle of its own: merged into something else
            # (the lamp post still echoing beside a sign, a pillar the camera sees)
            # it would take that thing's slower closing speed or its place
            # beside the path, and its "stop" would come late or not at all.
            match = None if us.held else self._closest_corridor(obstacles, us.forward_m, max_lateral=0.6)
            if match is None and not us.held:
                # A camera object straight ahead whose distance is unreliable (feet out
                # of view) or further than the echo is most likely the same thing.
                ahead = [o for o in obstacles if o.in_corridor and not o.behind
                         and abs(o.lateral_m) <= 0.6
                         and (o.distance_is_max or o.forward_m > us.forward_m)]
                match = min(ahead, key=lambda o: o.forward_m) if ahead else None
            if match is not None:
                # same object: the ultrasonic distance is the more accurate one
                match.forward_m = min(match.forward_m, us.forward_m)
                if match.closing_mps <= 0.1 < us.closing_mps or not match.closing_confirmed:
                    # (a camera closing speed not yet trusted for "stop" gives
                    # way to the echo's own: the ultrasonic's stop rules apply)
                    match.closing_mps, match.ttc_s = us.closing_mps, us.ttc_s
                    match.closing_confirmed = True
            else:
                obstacles.append(us)

        if depth_ok and depth.corridor is not None:
            self.depth_closing(depth.corridor, now)
            if self._closest_corridor(obstacles, depth.corridor.forward_m) is None:
                obstacles.append(depth.corridor)

        obstacles.extend(radar_obstacles)

        free = self._free_sides(obstacles, depth if depth_ok else None)
        clear_range = self.cfg.alerts.clear_range_m
        corridor_hits = [o for o in obstacles
                         if o.in_corridor and not o.behind and o.forward_m < clear_range]
        # "Path clear" needs a sensor that can see things YOLO doesn't know about.
        can_vouch = depth_ok or ultrasonic_working
        clear_confident = can_vouch and not corridor_hits and not ultrasonic_too_close
        if depth_ok and depth.corridor_clear_to_m < clear_range:
            clear_confident = False
        return Scene(timestamp=now, obstacles=obstacles, free_sides=free,
                     clear_confident=clear_confident, pose=pose)

    def _closest_corridor(self, obstacles: Sequence[Obstacle], forward_m: float,
                          max_lateral: float = 10.0) -> Optional[Obstacle]:
        best, best_d = None, MERGE_DISTANCE_M
        for o in obstacles:
            if not o.in_corridor or o.behind or abs(o.lateral_m) > max_lateral:
                continue
            d = abs(o.forward_m - forward_m)
            if d < best_d:
                best, best_d = o, d
        return best

    def _free_sides(self, obstacles: Sequence[Obstacle], depth: Optional[DepthResult]) -> List[str]:
        """Sides with open space. Only claimed when the depth map can see unknown objects."""
        if depth is None:
            return []
        cc = self.cfg.corridor
        left_blocked, right_blocked = depth.left_blocked, depth.right_blocked
        for o in obstacles:
            if o.behind or o.forward_m > 2.5:
                continue
            if -(cc.half_width_m + cc.side_width_m) < o.lateral_m <= -cc.half_width_m:
                left_blocked = True
            if cc.half_width_m <= o.lateral_m < cc.half_width_m + cc.side_width_m:
                right_blocked = True
        free = []
        if not left_blocked:
            free.append("left")
        if not right_blocked:
            free.append("right")
        return free
