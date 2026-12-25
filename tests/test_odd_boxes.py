"""camera_obstacles (and the tracker and alerts behind it) must never raise,
whatever boxes the detector gives: thousands of random odd boxes - zero height
or width, upside down, huge jumps, off the picture, far outside it, not a
number, the same time stamp twice, time going back (docs/messy_camera_progress.md, step 5)."""
import math
import random

import pytest

from soundvision.alerts import AlertEngine
from soundvision.config import Config
from soundvision.geometry import CameraModel, GroundModel
from soundvision.perception import SceneBuilder
from soundvision.tracker import Tracker
from soundvision.types import Detection, Pose, Scene, SystemStatus

PERSON, BICYCLE, CAR, CHAIR = 0, 1, 2, 56


def _builder(pitch_deg=16.0):
    cfg = Config()
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    g = GroundModel(cam, cfg.mount.camera_height_m)
    g.set_pose(Pose(math.radians(pitch_deg), 0.0, True))
    return SceneBuilder(cfg, g, (cam.height, cam.width)), cfg, cam


def _odd_box(rng, W, H, last):
    """One box, usually odd. last: the previous box of the same thing."""
    kind = rng.random()
    if last is not None and kind < 0.35:
        # the same thing again: a small move, or a huge jump of one edge
        x1, y1, x2, y2 = last
        if rng.random() < 0.5:
            return tuple(v + rng.uniform(-3, 3) for v in last)
        k = rng.choice([0.0, 0.01, 0.1, 0.3, 3.0, 10.0, 100.0])
        h = y2 - y1
        return rng.choice([(x1, y2 - h * k, x2, y2), (x1, y1, x2, y1 + h * k),
                           (x1, y1, x1 + (x2 - x1) * k, y2)])
    if kind < 0.45:                                   # zero height or width
        x, y = rng.uniform(0, W), rng.uniform(0, H)
        w = rng.choice([0.0, rng.uniform(0, W)])
        return (x, y, x + w, y) if rng.random() < 0.5 else (x, y, x, y + rng.uniform(0, H))
    if kind < 0.55:                                   # upside down / back to front
        x1, x2 = sorted((rng.uniform(0, W), rng.uniform(0, W)))
        y1, y2 = sorted((rng.uniform(0, H), rng.uniform(0, H)))
        return (x2, y2, x1, y1)
    if kind < 0.70:                                   # off the picture, partly or wholly
        return (rng.uniform(-2 * W, 2 * W), rng.uniform(-2 * H, 2 * H),
                rng.uniform(-2 * W, 3 * W), rng.uniform(-2 * H, 3 * H))
    if kind < 0.75:                                   # absurdly far outside
        s = rng.choice([1e6, -1e6, 1e12])
        return (s, s, s + 1.0, s + 1.0)
    if kind < 0.77:                                   # not a number
        return tuple(rng.choice([float("nan"), float("inf"), -float("inf"), 10.0]) for _ in range(4))
    if kind < 0.80:                                   # a pixel
        x, y = rng.uniform(0, W), rng.uniform(0, H)
        return (x, y, x + 1e-9, y + 1e-9)
    # an ordinary box somewhere
    x1, y1 = rng.uniform(-10, W), rng.uniform(-10, H)
    return (x1, y1, x1 + rng.uniform(1, W), y1 + rng.uniform(1, H))


def _times(rng, n):
    t, out = 0.0, []
    for _ in range(n):
        r = rng.random()
        if r < 0.10:
            pass                                       # the same time stamp twice
        elif r < 0.13:
            t -= rng.uniform(0.0, 0.2)                 # time going back
        elif r < 0.18:
            t += 1e-9                                  # all but the same
        elif r < 0.20:
            t += rng.uniform(0.5, 3.0)                 # a long gap
        else:
            t += 1 / 15
        out.append(t)
    return out


@pytest.mark.parametrize("seed", range(1, 9))
def test_camera_obstacles_never_raise_on_odd_boxes(seed):
    rng = random.Random(seed)
    b, cfg, cam = _builder(pitch_deg=rng.choice([0.0, 16.0, 40.0, -10.0]))
    W, H = cam.width, cam.height
    trk = Tracker()
    eng = AlertEngine(cfg)
    last = {}
    n_obstacles = 0
    for now in _times(rng, 1500):
        dets = []
        for thing in range(rng.choice([0, 1, 1, 2, 3, 5])):
            box = _odd_box(rng, W, H, last.get(thing))
            last[thing] = box
            dets.append(Detection(box, rng.choice([0.0, 0.3, 0.9, 1.0]),
                                  rng.choice([PERSON, BICYCLE, CAR, CHAIR])))
        tracks = trk.update(dets, now)
        obstacles = b.camera_obstacles(tracks, now)       # must not raise
        for o in obstacles:
            assert not math.isnan(o.forward_m) and not math.isnan(o.lateral_m)
            assert not math.isnan(o.closing_mps) and not math.isnan(o.ttc_s)
            assert o.ttc_s >= 0.0
        n_obstacles += len(obstacles)
        eng.update(Scene(now, obstacles, [], False), SystemStatus(), [], now)   # nor this
    assert n_obstacles > 100                              # it did see things
