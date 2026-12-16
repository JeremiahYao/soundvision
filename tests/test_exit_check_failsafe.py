"""The camera exit check fails safe: only a clear post beside the path with
clearly no overhead edge may cancel a "stop" (soundvision/exitcheck.py)."""
import math

import pytest

from soundvision.config import load_config
from soundvision.exitcheck import AWNING_SUPPORT, classify_exit
from soundvision.geometry import CameraModel
from soundvision.sim import SKY, Scenario, SimObject, SimWorld
from soundvision.types import Pose

PITCH = math.radians(16.0)


def _picture(objects, sky=None):
    cfg = load_config(None)
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    w = SimWorld(Scenario("t", "", 1.0, user_speed=0.0, objects=list(objects), sky=sky), cfg, cam)
    pose = Pose(PITCH, 0.0, True)
    frame = w.render(pose)
    w.ground.set_pose(pose)
    h = cfg.mount.camera_height_m - cfg.ultrasonic.below_camera_m
    top = math.radians(cfg.ultrasonic.half_beam_deg) - (PITCH + math.radians(cfg.ultrasonic.mount_pitch_deg))
    return frame, w.ground, h, top


def _overhead(forward, width, height=0.3, bottom=1.62, colour=(40, 90, 200)):
    return SimObject(None, forward, 0.0, width=width, height=height, bottom=bottom, colour=colour)


def _post(forward, lateral, width=0.15, height=4.0, colour=(140, 140, 135)):
    return SimObject(None, forward, lateral, width=width, height=height, colour=colour)


def _range(forward, h, bottom=1.62):
    return math.hypot(forward, bottom - h)


@pytest.mark.parametrize("width", [0.2, 0.3])
def test_a_narrow_hanging_sign_next_to_a_lamp_post_keeps_the_stop(width):
    """The old check measured the overhead edge over the whole 0.7 m path: a
    0.2 m sign covered too little of it, and the lamp post looked like a side
    post, so the "stop" was dropped."""
    frame, g, h, top = _picture([_overhead(1.1, width), _post(1.2, 0.6, width=0.12)])
    v = classify_exit(frame, g, _range(1.1, h), h, top)
    assert not v.side and v.awning_support >= AWNING_SUPPORT, v


def test_a_thin_branch_with_its_trunk_beside_the_path_keeps_the_stop():
    frame, g, h, top = _picture([_overhead(1.1, 2.4, height=0.07, colour=(40, 60, 80)),
                                 _post(1.1, 0.75, width=0.3, colour=(45, 70, 95))])
    assert not classify_exit(frame, g, _range(1.1, h), h, top).side


@pytest.mark.parametrize("colour,sky", [(SKY, None), ((26, 26, 28), (28, 28, 30))])
def test_an_awning_with_no_visible_edge_keeps_the_stop(colour, sky):
    """As bright as the sky behind it, or dark in front of a dark arcade: no
    edge to see, and no post either, so nothing clear enough to cancel."""
    frame, g, h, top = _picture([_overhead(1.1, 1.2, height=0.4, colour=colour)], sky=sky)
    assert not classify_exit(frame, g, _range(1.1, h), h, top).side


def test_a_post_beside_the_path_with_nothing_above_still_cancels():
    frame, g, h, top = _picture([_post(0.78, 0.5, height=2.5)])
    assert classify_exit(frame, g, math.hypot(0.78, 0.425), h, top).side


def test_the_overhead_edge_is_looked_for_in_short_pieces():
    from soundvision import exitcheck
    assert exitcheck.PIECE_M <= 0.2 and exitcheck.PATH_HALF_M >= 0.4
    assert exitcheck.AWNING_SUPPORT < exitcheck.POST_SUPPORT
