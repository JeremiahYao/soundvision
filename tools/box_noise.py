#!/usr/bin/env python3
"""How messy are the camera's boxes? Measured from a real recording.

    python tools/time_pipeline.py --save-boxes --seconds 120    record (writes boxes.csv)
    python tools/box_noise.py logs/timing/<run>/boxes.csv       measure it

It measures, for every tracked object:

  (a) wobble: how far each box edge moves from frame to frame once the
      object's own movement is taken out (a straight line through the three
      frames before and after);
  (b) height jumps: how often the box height changes by more than 25% in one
      frame, by how much, and whether the top or the bottom edge moved;
  (c) flicker: seen, missed, seen again (frames missed while it is tracked);
  (d) merges (two objects reported as one box for a frame) and ID switches
      (a track ends and a new one starts in the same place).

and prints them in plain words and as the simulator's settings (SimSpecs in
soundvision/sim.py, used by `--sim all --camera messy`), so the simulated
camera can be made as messy as the real one. It needs a few hundred frames of
people or things in view; the more, the better (two minutes of walking about
in a room is a good start).
"""
from __future__ import annotations

import argparse
import csv
import statistics as st
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

NEIGHBOURS = 3              # frames on each side for the "smooth" reference
MAX_GAP_FRAMES = 3          # neighbours may be this many frames apart
JUMP = 0.25                 # a height change of more than 25% is a jump
BOTTOM_MOVE = 0.08          # the bottom edge moved by more than 8% of the height
WOBBLE_K = 1.98             # simulator's "up to +-N px" from the median residual
                            # (uniform noise, the reference fitted on 6 neighbours)
BASE_MISS = 0.03            # the simulator already misses 3% of large boxes (p_detect_large)
ID_SWITCH_IOU = 0.3
ID_SWITCH_GAP = 15          # frames: the tracker forgets a track after 0.5 s
MIN_H_WOBBLES = 8.0         # judge jumps only on boxes this many wobbles high: on a
                            # small box the wobble alone changes the height by 25%
MIN_H_WOBBLES_BOTTOM = 20.0 # ... and bottom moves (8%) on boxes this many wobbles high


@dataclass
class Box:
    frame: int
    t: float
    track: str
    cls: str
    x1: float
    y1: float
    x2: float
    y2: float

    @property
    def h(self) -> float:
        return self.y2 - self.y1

    @property
    def w(self) -> float:
        return self.x2 - self.x1


@dataclass
class Measured:
    frames: int = 0
    seconds: float = 0.0
    tracks: int = 0
    boxes: int = 0
    wobble_px: Optional[float] = None          # simulator's "up to +-N px"
    wobble_samples: int = 0
    checked: int = 0                           # frames with neighbours on both sides
    checked_big: int = 0                       # ... of boxes big enough for bottom moves
    top_jumps: List[float] = field(default_factory=list)      # height ratio of each
    bottom_moves: List[float] = field(default_factory=list)   # bottom move / height
    bottom_jumps: List[float] = field(default_factory=list)   # height ratio of each
    step_pairs: int = 0                        # consecutive frame pairs of one track
    step_jumps: List[float] = field(default_factory=list)     # frame-to-frame ratio > 25%
    tracked_frames: int = 0                    # frames inside a track's life
    missed_frames: int = 0
    gaps: Dict[int, int] = field(default_factory=dict)        # gap length -> count
    near_pairs: int = 0                        # frames where two tracks are close
    merges: int = 0
    id_switches: int = 0


def read_boxes(path) -> Tuple[Dict[int, float], List[Box]]:
    """All frames (number -> time) and all boxes with a track."""
    frames: Dict[int, float] = {}
    boxes: List[Box] = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            n, t = int(r["frame"]), float(r["t_s"])
            frames[n] = t
            if r.get("x1", "") == "" or r.get("track_id", "") == "":
                continue
            boxes.append(Box(n, t, r["track_id"], r["class_id"], float(r["x1"]), float(r["y1"]),
                             float(r["x2"]), float(r["y2"])))
    return frames, boxes


def _theil_sen(pts: Sequence[Tuple[float, float]], at: float) -> float:
    """A straight line through the points that a few wild ones don't move."""
    slopes = [(b[1] - a[1]) / (b[0] - a[0]) for i, a in enumerate(pts) for b in pts[i + 1:]
              if b[0] != a[0]]
    m = st.median(slopes) if slopes else 0.0
    c = st.median([y - m * t for t, y in pts])
    return m * at + c


def _iou(a: Box, b: Box) -> float:
    ix = max(0.0, min(a.x2, b.x2) - max(a.x1, b.x1))
    iy = max(0.0, min(a.y2, b.y2) - max(a.y1, b.y1))
    inter = ix * iy
    union = a.w * a.h + b.w * b.h - inter
    return inter / union if union > 0 else 0.0


def _near(a: Box, b: Box) -> bool:
    """Overlapping, or closer than half a box width: could come as one box."""
    gap = max(a.x1, b.x1) - min(a.x2, b.x2)
    vgap = max(a.y1, b.y1) - min(a.y2, b.y2)
    return gap < 0.5 * min(a.w, b.w) and vgap < 0.5 * min(a.h, b.h)


def measure(frames: Dict[int, float], boxes: List[Box]) -> Measured:
    m = Measured(frames=len(frames), boxes=len(boxes))
    if frames:
        m.seconds = max(frames.values()) - min(frames.values())
    by_track: Dict[str, List[Box]] = defaultdict(list)
    for b in boxes:
        by_track[b.track].append(b)
    for seq in by_track.values():
        seq.sort(key=lambda b: b.frame)
    m.tracks = len(by_track)
    by_frame: Dict[int, Dict[str, Box]] = defaultdict(dict)
    for b in boxes:
        by_frame[b.frame][b.track] = b

    def windows(seq):
        """Each box with NEIGHBOURS seen frames on both sides, close in time."""
        for i, b in enumerate(seq):
            before = seq[max(0, i - NEIGHBOURS):i]
            after = seq[i + 1:i + 1 + NEIGHBOURS]
            if len(before) < NEIGHBOURS or len(after) < NEIGHBOURS:
                continue
            if b.frame - before[0].frame > NEIGHBOURS * (MAX_GAP_FRAMES + 1) or \
                    after[-1].frame - b.frame > NEIGHBOURS * (MAX_GAP_FRAMES + 1):
                continue
            yield b, before + after

    # (a) wobble, from the side edges first (a jump of the top or bottom doesn't move them)
    side: List[float] = []
    for seq in by_track.values():
        for b, nb in windows(seq):
            for name in ("x1", "x2"):
                side.append(getattr(b, name) - _theil_sen([(x.t, getattr(x, name)) for x in nb], b.t))
    wob = WOBBLE_K * st.median(abs(r) for r in side) if side else 0.0

    residuals: List[float] = []
    for seq in by_track.values():
        # (c) flicker: frames missed between the first and the last sighting
        for a, b in zip(seq, seq[1:]):
            gap = b.frame - a.frame - 1
            if gap > 0:
                m.gaps[gap] = m.gaps.get(gap, 0) + 1
                m.missed_frames += gap
        if seq:
            m.tracked_frames += seq[-1].frame - seq[0].frame + 1
        # frame-to-frame height change, as it is
        for a, b in zip(seq, seq[1:]):
            if b.frame == a.frame + 1 and a.h > 0:
                m.step_pairs += 1
                r = b.h / a.h
                if abs(r - 1.0) > JUMP:
                    m.step_jumps.append(r)
        # (a), (b): each frame against its neighbours
        for b, nb in windows(seq):
            h_ref = st.median(x.h for x in nb)
            if h_ref <= 0 or h_ref < MIN_H_WOBBLES * wob:
                continue
            m.checked += 1
            big = h_ref >= MIN_H_WOBBLES_BOTTOM * wob
            m.checked_big += big
            ratio = b.h / h_ref
            top_dev = abs(b.y1 - st.median(x.y1 for x in nb))
            bottom_dev = b.y2 - st.median(x.y2 for x in nb)
            jumped = abs(ratio - 1.0) > JUMP
            if jumped and top_dev >= abs(bottom_dev):
                m.top_jumps.append(ratio)
            elif jumped and big:
                m.bottom_jumps.append(ratio)
            if big and (not jumped or top_dev < abs(bottom_dev)):
                if abs(bottom_dev) > BOTTOM_MOVE * h_ref:
                    m.bottom_moves.append(bottom_dev / h_ref)
            if jumped or abs(bottom_dev) > BOTTOM_MOVE * h_ref:
                continue
            for name in ("x1", "x2", "y1", "y2"):
                pts = [(x.t, getattr(x, name)) for x in nb]
                residuals.append(getattr(b, name) - _theil_sen(pts, b.t))
    if residuals:
        m.wobble_samples = len(residuals)
        m.wobble_px = WOBBLE_K * st.median(abs(r) for r in residuals)

    # (d) merges: a box swallows a close neighbour that is missing just then.
    # Out of the frames where the two could have come together: both seen, or merged.
    def cover(a: Box, b: Box) -> float:
        """Share of b's area inside a."""
        inside = max(0.0, min(a.x2, b.x2) - max(a.x1, b.x1)) * max(0.0, min(a.y2, b.y2) - max(a.y1, b.y1))
        return inside / (b.w * b.h) if b.w * b.h > 0 else 0.0
    for n in sorted(by_frame):
        here = by_frame[n]
        prev, nxt = by_frame.get(n - 1, {}), by_frame.get(n + 1, {})
        both = [k for k in prev if k in nxt]
        for i, a in enumerate(both):
            for b_id in both[i + 1:]:
                pa, pb = prev[a], prev[b_id]
                if not _near(pa, pb) or cover(pa, pb) >= 0.5 or cover(pb, pa) >= 0.5:
                    continue        # far apart, or one already covers the other
                if a in here and b_id in here:
                    m.near_pairs += 1
                    continue
                for kept, lost in ((a, b_id), (b_id, a)):
                    if kept in here and lost not in here and cover(here[kept], prev[lost]) >= 0.6:
                        m.merges += 1
                        m.near_pairs += 1
    # ID switches: a track ends and a new one of the same kind starts in its place
    starts = sorted((seq[0] for seq in by_track.values()), key=lambda b: b.frame)
    ends = [seq[-1] for seq in by_track.values()]
    for e in ends:
        for s in starts:
            if s.track != e.track and s.cls == e.cls and 0 < s.frame - e.frame <= ID_SWITCH_GAP \
                    and _iou(e, s) >= ID_SWITCH_IOU:
                m.id_switches += 1
                break
    return m


def _far_end(xs: List[float], threshold: float, above: bool = True) -> float:
    """Where a range drawn evenly (as the simulator does) ends, from the values
    seen beyond the threshold: their mean is half-way. Steadier than the most
    extreme one, which wobble and a second jump in the same frame push out.
    The threshold itself when there are none."""
    beyond = [x for x in xs if (x > threshold if above else x < threshold)]
    if not beyond:
        return threshold
    return 2.0 * st.mean(beyond) - threshold


def settings(m: Measured) -> Dict[str, float]:
    """The simulator's settings (SimSpecs) that would make boxes this messy."""
    out: Dict[str, float] = {}
    if m.wobble_px is not None:
        out["box_jitter_px"] = round(m.wobble_px, 1)
    if m.checked:
        tops = m.top_jumps
        lo = _far_end([r for r in tops if r < 1.0], 0.75, above=False)
        hi = _far_end([r for r in tops if r > 1.0], 1.25)
        # the simulator draws the new height from lo..hi x the real one; only
        # the part beyond +-25% shows as a jump
        seen = ((0.75 - lo) + (hi - 1.25)) / (hi - lo) if hi > lo else 0.0
        out["box_top_jump_p"] = round(min(1.0, len(tops) / m.checked / seen), 3) if seen > 0 else 0.0
        out["box_top_jump_lo"] = round(lo, 2)
        out["box_top_jump_hi"] = round(hi, 2)
        moves = [abs(x) for x in m.bottom_moves] + [abs(r - 1.0) for r in m.bottom_jumps]
        if moves and m.checked_big:
            top = _far_end(moves, BOTTOM_MOVE)
            seen_b = (top - BOTTOM_MOVE) / top if top > BOTTOM_MOVE else 0.0
            out["box_bottom_jump_p"] = round(min(1.0, len(moves) / m.checked_big / seen_b), 3) if seen_b else 0.0
            out["box_bottom_jump_max"] = round(top, 2)
        else:
            out["box_bottom_jump_p"] = 0.0
            out["box_bottom_jump_max"] = 0.0
    if m.tracked_frames:
        out["box_extra_miss_p"] = round(max(0.0, m.missed_frames / m.tracked_frames - BASE_MISS), 3)
    if m.near_pairs:
        out["box_merge_p"] = round(m.merges / m.near_pairs, 3)
    return out


def _pct(a: float, b: float) -> str:
    return f"{100.0 * a / b:.1f}%" if b else "n/a"


def report(m: Measured) -> str:
    s = settings(m)
    lines = [f"# Box noise from {m.frames} frames ({m.seconds:.0f} s), {m.boxes} boxes, {m.tracks} tracks", ""]
    if m.checked < 100:
        lines += [f"Only {m.checked} frames could be checked against their neighbours: record longer, "
                  "with people or things in view, for numbers you can trust.", ""]
    lines.append("## What the boxes do")
    if m.wobble_px is not None:
        lines.append(f"- (a) Wobble: once the object's own movement is taken out, each box edge moves by "
                     f"about {m.wobble_px / WOBBLE_K:.1f} px from frame to frame (typical), up to about "
                     f"+-{m.wobble_px:.1f} px ({m.wobble_samples} edge positions).")
    else:
        lines.append("- (a) Wobble: not enough frames in a row to measure.")
    lines.append(f"- (b) Height jumps: from one frame to the next the box height changed by more than 25% "
                 f"in {_pct(len(m.step_jumps), m.step_pairs)} of {m.step_pairs} frame pairs"
                 + (f" (to {min(m.step_jumps):.2f}-{max(m.step_jumps):.2f} x the height)." if m.step_jumps else "."))
    lines.append(f"  Against its neighbours, the top edge jumped in {_pct(len(m.top_jumps), m.checked)} "
                 f"of {m.checked} frames"
                 + (f" (height {min(m.top_jumps):.2f}-{max(m.top_jumps):.2f} x)" if m.top_jumps else "")
                 + f"; the bottom edge moved by more than 8% of the height in "
                 f"{_pct(len(m.bottom_moves) + len(m.bottom_jumps), m.checked_big)} of {m.checked_big} frames "
                 f"(of boxes big enough to tell)"
                 + (f" (up to {max(abs(x) for x in m.bottom_moves + [r - 1 for r in m.bottom_jumps]):.0%})"
                    if m.bottom_moves or m.bottom_jumps else "") + ".")
    gaps = ", ".join(f"{k} frame{'s' if k > 1 else ''}: {v}" for k, v in sorted(m.gaps.items())) or "none"
    lines.append(f"- (c) Flicker: while tracked, an object was missed in {_pct(m.missed_frames, m.tracked_frames)} "
                 f"of its frames: {sum(m.gaps.values())} times seen, missed, seen again (gaps of {gaps}).")
    lines.append(f"- (d) Merges: two close objects came as one box in {_pct(m.merges, m.near_pairs)} of "
                 f"{m.near_pairs} frames where they were close. ID switches (a track ended and a new one "
                 f"started in its place): {m.id_switches}"
                 + (f", {m.id_switches / m.seconds * 60:.1f} a minute." if m.seconds > 0 else "."))
    lines += ["", "## As simulator settings (SimSpecs in soundvision/sim.py, `--camera messy`)", "", "```"]
    words = {
        "box_jitter_px": "each box edge moves by up to +- this many px a frame",
        "box_top_jump_p": "share of frames in which the box top jumps ...",
        "box_top_jump_lo": "... so that the height becomes this ...",
        "box_top_jump_hi": "... to this many times the real height",
        "box_bottom_jump_p": "share of frames in which the bottom edge moves ...",
        "box_bottom_jump_max": "... by up to this share of the height, up or down",
        "box_extra_miss_p": "share of frames missed on top of the simulator's own 3%",
        "box_merge_p": "share of frames in which two close boxes come as one",
    }
    for k, v in s.items():
        lines.append(f"{k} = {v:<8g} # {words[k]}")
    lines += ["```", "", "The simulator's clean camera has box_jitter_px = 2 and the rest 0. ID switches are "
              "not a setting: they follow from the misses and merges."]
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("boxes", help="boxes.csv from tools/time_pipeline.py --save-boxes")
    args = ap.parse_args(argv)
    frames, boxes = read_boxes(args.boxes)
    print(report(measure(frames, boxes)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
