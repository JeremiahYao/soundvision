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

log = logging.getLogger(__name__)

# A camera obstacle and an ultrasonic/depth reading closer than this are the same thing.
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
        fwd, lat, ok = self.ground.ground_point(cu, y2)
        if not bool(ok):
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
            lat_speed = tr.lateral_speed()
            z = max(fwd, 0.3)
            half_w = 0.5 * (x2 - x1) / self.ground.cam.fx * z
            in_now = abs(lat) - half_w < cc.half_width_m and fwd < cc.max_range_m
            ttc = fwd / closing if closing > 0.1 else float("inf")
            loom = tr.looming_ttc()
            if loom < ttc:
                # growing box: trust the looming estimate (no distance needed)
                ttc = loom
                closing = max(closing, fwd / loom)
            will_cross = False
            if closing > 0.1 and ttc < 4.0:
                lat_at = lat + lat_speed * ttc
                will_cross = abs(lat_at) - half_w < cc.half_width_m + 0.2
            out.append(Obstacle(
                source="camera", label=SPOKEN_LABELS[tr.class_id], forward_m=fwd,
                lateral_m=lat, in_corridor=bool(in_now or will_cross),
                height_band=self._height_band(tr, fwd), closing_mps=closing, ttc_s=ttc,
                track_id=tr.id, class_id=tr.class_id, distance_is_max=is_max,
                clearance_m=0.0 if will_cross else max(0.0, abs(lat) - half_w)))
        return out

    # -- ultrasonic ----------------------------------------------------------
    def ultrasonic_obstacle(self, metres: Optional[float], now: float) -> Optional[Obstacle]:
        """The obstacle the ultrasonic sensor sees now, or None."""
        if metres is None:
            self._us_history = [p for p in self._us_history if now - p[0] < 0.3]
            return None
        self._us_history.append((now, metres))
        self._us_history = [p for p in self._us_history if now - p[0] <= 0.8]
        if self._us_long and abs(metres - self._us_long[-1][1]) > 0.5:
            self._us_long = []                     # a different echo
        self._us_long.append((now, metres))
        self._us_long = [p for p in self._us_long if now - p[0] <= 3.0]
        slope = fit_slope(self._us_history)
        closing = -slope if slope is not None else 0.0
        ttc = metres / closing if closing > 0.1 else float("inf")
        return Obstacle(source="ultrasonic", label="obstacle", forward_m=metres, lateral_m=0.0,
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
                             pose: Optional[Pose] = None) -> List[Obstacle]:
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

        A held obstacle starts where something leaving through the top of the
        beam would be (forward = range x cos of the beam's top-edge angle) and
        moves closer at the walking speed from _echo_speed()."""
        uc = self.cfg.ultrasonic
        out: List[Obstacle] = []
        us = self.ultrasonic_obstacle(metres, now)
        coast = self._coasted(now)
        if (coast is not None and clear_to_m is not None and clear_to_m > coast.forward_m + 0.5
                and self._head_in_view(coast.forward_m)):
            coast, self._us_last = None, None
        if us is not None:
            out.append(us)
            if coast is not None and us.forward_m > coast.forward_m + 0.5:
                out.append(coast)          # something further away came into the beam
            else:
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
                fwd = us.forward_m * math.cos(top_edge)
                self._us_last = (now, fwd, speed) if speed > 0.0 else None
                self._us_exit = (us.forward_m, top_edge)
                self.exit_verdict = None
        elif coast is not None:
            if self.exit_verdict is None and self._us_exit is not None:
                self.exit_verdict = self._check_exit(pose)
            if self.exit_verdict is not None and self.exit_verdict.side:
                self._us_last = None           # a post beside the path: no hold
            else:
                out.append(coast)
        else:
            self._us_last = None
        return out

    def _check_exit(self, pose: Optional[Pose]):
        """Ask the camera whether the echo left through the side of the beam
        (exitcheck.py). Only in the moment the echo is lost; cheap (two small
        edge checks on a half-size picture)."""
        uc = self.cfg.ultrasonic
        if not uc.exit_check or self.frame is None or pose is None:
            return None
        from .exitcheck import classify_exit
        r, top_edge = self._us_exit
        h = self.cfg.mount.camera_height_m - uc.below_camera_m
        try:
            v = classify_exit(self.frame, self.ground, r, h, top_edge)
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
              radar_obstacles: Sequence[Obstacle]) -> Scene:
        obstacles = self.camera_obstacles(tracks, now, depth, depth_pipe)
        depth_ok = depth is not None and depth.valid

        clear_to = depth.body_clear_to_m if depth_ok else None
        for us in self.ultrasonic_obstacles(ultrasonic_m, now, clear_to, pose):
            match = self._closest_corridor(obstacles, us.forward_m, max_lateral=0.6)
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
                if match.closing_mps <= 0.1 < us.closing_mps:
                    match.closing_mps, match.ttc_s = us.closing_mps, us.ttc_s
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
        clear_confident = can_vouch and not corridor_hits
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
