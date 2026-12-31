"""Regression test for the crash on the Pi (25 Dec 2026): a close camera track
whose box height jumps (a small box suddenly becomes a big one) made
Track.size_ttc_now return 0.0, and camera_obstacles divided by it
(ZeroDivisionError: float division by zero, perception.py)."""
import math

from soundvision.config import Config
from soundvision.geometry import CameraModel, GroundModel
from soundvision.perception import SceneBuilder
from soundvision.tracker import Track
from soundvision.types import Detection, Pose


def _builder():
    cfg = Config()
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    g = GroundModel(cam, cfg.mount.camera_height_m)
    g.set_pose(Pose(math.radians(16.0), 0.0, True))
    return SceneBuilder(cfg, g, (cam.height, cam.width)), g, cfg


def _foot_box(g, fwd, height_px, width_m=0.5):
    u, v, _ = g.project([fwd, fwd], [-width_m / 2, width_m / 2], [0.0, 0.0])
    y_foot = float(v[0])
    return (float(u[0]), y_foot - height_px, float(u[1]), y_foot)


def test_box_height_jump_gives_zero_ttc_without_crashing(monkeypatch):
    """The box height jumps 40 -> 320 -> 330 px over three frames, 2 m ahead
    (within the 2.7 m where the box-height estimate is used): an ordinary
    straight line through 1 / height is below zero at the latest box, and
    Track.size_ttc_now said 0.0. (Today's fit leaves the jumped box out, see
    below, and can't say 0.0 any more; the guard, perception.MIN_TTC_S, stays
    for whatever else might.)"""
    monkeypatch.setattr(Track, "size_ttc_now", lambda self, window_s=0.8: 0.0)
    b, g, cfg = _builder()
    tr = None
    out = None
    for k, h in enumerate([40.0, 320.0, 330.0]):
        now = k / 15
        det = Detection(_foot_box(g, 2.0, h), 0.9, 0)
        if tr is None:
            tr = Track(1, det, now)
        else:
            tr.update(det, now)
        out = b.camera_obstacles([tr], now)      # used to raise ZeroDivisionError
    assert out
    for o in out:
        assert o.ttc_s >= 0.0
        assert math.isfinite(o.closing_mps)


def test_the_jumped_box_is_now_left_out():
    """The same boxes with their distances, as camera_obstacles sees them:
    the 40 px box's height x distance is an eighth of the others', so it is
    left out (Track.steady_sizes), and there is no estimate, nor a crash."""
    b, g, cfg = _builder()
    tr = None
    for k, h in enumerate([40.0, 320.0, 330.0]):
        now = k / 15
        det = Detection(_foot_box(g, 2.0, h), 0.9, 0)
        if tr is None:
            tr = Track(1, det, now)
        else:
            tr.update(det, now)
        out = b.camera_obstacles([tr], now)
    assert [round(h) for _, h in tr.steady_sizes()] == [320, 330]
    assert tr.size_ttc_now() == float("inf")
    for o in out:
        assert o.ttc_s >= 0.0 and math.isfinite(o.closing_mps)
