"""Log every rear radar target to a CSV, and summarise a log.

    python tools/check_hardware.py radar 120 --log radar.csv
    python tools/radar_report.py radar.csv

The log holds every report the LD2450 sends, before any filtering: one row per
target (time_s, slot, x_m, y_m, speed_mps, distance_m), or one row with an
empty slot when the report had no target, so gaps in the reports show.
"""
from __future__ import annotations

import csv
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional

FIELDS = ["time_s", "slot", "x_m", "y_m", "speed_mps", "distance_m"]


class RadarLogger:
    """Radar listener: writes each report as it arrives."""

    def __init__(self, path, t0: float = 0.0):
        self.path = Path(path)
        self.t0 = t0
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = open(self.path, "w", newline="", encoding="utf-8")
        self._w = csv.writer(self._fh)
        self._w.writerow(FIELDS)
        self.reports = 0

    def __call__(self, t: float, targets) -> None:
        self.reports += 1
        ts = f"{t - self.t0:.4f}"
        if not targets:
            self._w.writerow([ts, "", "", "", "", ""])
        for i, tg in enumerate(targets):
            self._w.writerow([ts, i, f"{tg.x_mm / 1000:.3f}", f"{tg.y_mm / 1000:.3f}",
                              f"{tg.speed_cms / 100:.2f}", f"{tg.distance_m:.3f}"])
        if self.reports % 10 == 0:
            self._fh.flush()

    def close(self) -> None:
        self._fh.close()


def read_log(path) -> List[tuple]:
    """[(time, [RadarTarget, ...]), ...] in time order."""
    from .sensors.radar import RadarTarget

    frames = {}
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            t = float(row["time_s"])
            lst = frames.setdefault(t, [])
            if row["slot"] != "":
                lst.append(RadarTarget(x_mm=int(round(float(row["x_m"]) * 1000)),
                                       y_mm=int(round(float(row["y_m"]) * 1000)),
                                       speed_cms=int(round(float(row["speed_mps"]) * 100)),
                                       resolution_mm=0))
    return sorted(frames.items())


@dataclass
class TrackInfo:
    id: int
    first: float
    last: float
    points: int
    max_m: float
    min_m: float
    smooth: bool

    @property
    def duration(self) -> float:
        return self.last - self.first


@dataclass
class Report:
    reports: int
    duration_s: float
    report_rate_hz: float
    tracks: List[TrackInfo]
    report_gaps: List[tuple] = field(default_factory=list)     # (start, length) without reports
    tracking_gaps: List[tuple] = field(default_factory=list)   # (start, length) nobody followed
    farthest_m: Optional[float] = None
    ghosts: List[TrackInfo] = field(default_factory=list)

    def lines(self) -> List[str]:
        out = [f"{self.reports} reports over {self.duration_s:.0f} s ({self.report_rate_hz:.1f} a second; "
               f"the LD2450 sends about 10)"]
        followed = [t for t in self.tracks if t not in self.ghosts]
        if self.farthest_m is None:
            out.append("FARTHEST: nobody was followed for 1 s or more")
        else:
            out.append(f"FARTHEST a target was followed: {self.farthest_m:.1f} m "
                       f"({len(followed)} targets followed for 1 s or more)")
        if self.report_gaps:
            out.append(f"GAPS in the reports (sensor or wiring): {len(self.report_gaps)}, longest "
                       f"{max(g[1] for g in self.report_gaps):.1f} s")
            for s, g in self.report_gaps[:10]:
                out.append(f"    at {s:6.1f} s: {g:.1f} s without a report")
        else:
            out.append("GAPS in the reports: none")
        if self.tracking_gaps:
            out.append(f"GAPS in tracking (nobody followed): {len(self.tracking_gaps)}, longest "
                       f"{max(g[1] for g in self.tracking_gaps):.1f} s")
            for s, g in self.tracking_gaps[:10]:
                out.append(f"    from {s:6.1f} s for {g:.1f} s")
        else:
            out.append("GAPS in tracking: none")
        near = sum(1 for g in self.ghosts if g.max_m < 0.6)
        out.append(f"SHORT-LIVED targets (probably ghosts: rain, leaves, the wearer's arm): "
                   f"{len(self.ghosts)}" + (f", {near} of them within 0.6 m (the arm?)" if self.ghosts else ""))
        for g in self.ghosts[:10]:
            out.append(f"    at {g.first:6.1f} s, {g.min_m:.1f}-{g.max_m:.1f} m, {g.points} reports")
        return out


def analyse(frames: List[tuple], gap_s: float = 0.5, ghost_s: float = 0.5,
            follow_s: float = 1.0) -> Report:
    """Follow targets the same way the device does (but out to 20 m, to see
    the radar's real range)."""
    from .config import RadarConfig
    from .sensors.radar import Radar

    if not frames:
        return Report(0, 0.0, 0.0, [])
    cfg = RadarConfig(max_range_m=20.0)
    radar = Radar(cfg, clock=lambda: 0.0)
    info = {}
    times = [t for t, _ in frames]
    followed_at = []
    for t, targets in frames:
        radar.push(targets, t=t)
        for tr in list(radar._tracks.values()):
            pt, d, _ = tr.history[-1]
            if pt != t:
                continue
            i = info.get(tr.id)
            if i is None:
                info[tr.id] = TrackInfo(tr.id, t, t, 1, d, d, False)
            else:
                i.last, i.points = t, i.points + 1
                i.max_m, i.min_m = max(i.max_m, d), min(i.min_m, d)
            info[tr.id].smooth = tr.established(cfg.min_track_points, cfg.max_jitter_m)
        if any(o for o in radar.obstacles(t)):
            followed_at.append(t)
    tracks = sorted(info.values(), key=lambda i: i.first)
    duration = times[-1] - times[0]
    rate = (len(times) - 1) / duration if duration > 0 else 0.0
    report_gaps = [(a, b - a) for a, b in zip(times, times[1:]) if b - a > gap_s]
    tracking_gaps = []
    if followed_at:
        for a, b in zip(followed_at, followed_at[1:]):
            if b - a > gap_s:
                tracking_gaps.append((a, b - a))
    ghosts = [i for i in tracks if i.duration < ghost_s or i.points < cfg.min_track_points]
    long = [i for i in tracks if i.duration >= follow_s and i not in ghosts]
    farthest = max((i.max_m for i in long), default=None)
    return Report(len(times), duration, rate, tracks, report_gaps, tracking_gaps, farthest, ghosts)


