"""Posts beside the path vs awnings above it: "stop" only for what the user
would walk into (README, Known limits: Ultrasonic hold)."""
import copy
import math

import pytest

from soundvision.alerts import AlertEngine
from soundvision.config import Config, load_config
from soundvision.exitcheck import classify_exit
from soundvision.geometry import CameraModel, GroundModel
from soundvision.perception import SceneBuilder
from soundvision.sim import SimObject, Scenario, SimWorld, scenarios
from soundvision.simsession import SimSession
from soundvision.types import Obstacle, Pose, Scene, SystemStatus

PITCH = math.radians(16.0)


def _scene(obstacles):
    return Scene(timestamp=0.0, obstacles=list(obstacles), free_sides=[], clear_confident=False)


def _said(obstacle, t=1.0):
    eng = AlertEngine(Config())
    return [a.text for a in eng.update(_scene([obstacle]), SystemStatus(), [], t)[0]]


# --- "stop" only within body width ----------------------------------------------

def test_stop_only_for_something_within_body_width():
    def post(clearance):
        return Obstacle("depth", "obstacle", 0.6, 0.45, True, closing_mps=0.8, ttc_s=0.75,
                        clearance_m=clearance)
    assert "stop" in _said(post(0.1))                    # would hit the shoulder
    side = _said(post(Config().corridor.stop_half_width_m + 0.05))
    assert "stop" not in side and any("obstacle" in s for s in side)   # still warned
    # an ultrasonic echo has no known direction: it counts as straight ahead
    assert "stop" in _said(Obstacle("ultrasonic", "obstacle", 0.6, 0.0, True,
                                    closing_mps=0.8, ttc_s=0.75))


def test_settings_agree_on_the_body_width():
    cfg = Config()
    assert 0.2 < cfg.corridor.stop_half_width_m < cfg.corridor.half_width_m


# --- depth closing speed ---------------------------------------------------------

def _builder(pitch=PITCH):
    cfg = Config()
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    g = GroundModel(cam, cfg.mount.camera_height_m)
    g.set_pose(Pose(pitch, 0.0, True))
    return SceneBuilder(cfg, g, (cam.height, cam.width))


def test_depth_closing_speed_needs_enough_frames():
    b = _builder()
    o = Obstacle("depth", "obstacle", 2.9, 0.4, True)
    b.depth_closing(o, 0.0)
    o = Obstacle("depth", "obstacle", 2.7, 0.4, True)
    b.depth_closing(o, 0.07)                             # two noisy frames: 3 m/s
    assert o.closing_mps == 0.0


# --- the hold -----------------------------------------------------------------------

def _walk_under_awning(b, pose, rise=0.39, speed=0.8, start=4.0, end=1.15, dt=0.1):
    """Ranges to an awning edge `rise` m above the sensor while walking toward it."""
    t, d = 0.0, start
    while d > end:
        b.ultrasonic_obstacles(math.hypot(d, rise), t, pose=pose)
        t, d = t + dt, d - speed * dt
    return t, d


def test_echo_speed_is_the_walking_speed_although_the_range_shrinks_slower():
    b = _builder()
    pose = Pose(PITCH, 0.0, True)
    _walk_under_awning(b, pose, speed=1.1)
    assert b._echo_speed() == pytest.approx(1.1, abs=0.05)


def test_held_obstacle_starts_at_the_beam_top_edge_and_moves_at_walking_speed():
    cfg = Config()
    b = _builder()
    pose = Pose(PITCH, 0.0, True)
    t, d = _walk_under_awning(b, pose, speed=1.1)
    r = math.hypot(d + 1.1 * 0.1, 0.39)                  # last reading
    held = b.ultrasonic_obstacles(None, t, pose=pose)
    assert len(held) == 1 and held[0].held
    top = math.radians(cfg.ultrasonic.half_beam_deg) - (PITCH + math.radians(cfg.ultrasonic.mount_pitch_deg))
    assert held[0].forward_m == pytest.approx(r * math.cos(top) - 1.1 * 0.1, abs=0.05)
    assert held[0].closing_mps == pytest.approx(1.1, abs=0.06)


def test_held_obstacle_never_slower_than_the_minimum_walking_speed():
    b = _builder()
    pose = Pose(PITCH, 0.0, True)
    t = 0.0
    for d in (1.30, 1.25, 1.20):                          # 0.5 m/s, too few readings for a fit
        b.ultrasonic_obstacles(d, t, pose=pose)
        t += 0.1
    held = b.ultrasonic_obstacles(None, t, pose=pose)
    assert held and held[0].closing_mps >= Config().ultrasonic.hold_min_walk_mps


def test_depth_cannot_cancel_a_hold_it_cannot_see():
    b = _builder()
    pose = Pose(PITCH, 0.0, True)
    assert b._head_in_view(1.2) and not b._head_in_view(0.5)
    t, _ = _walk_under_awning(b, pose, end=0.6)
    # the depth map says "clear", but at 0.5 m the head height is above the picture
    assert b.ultrasonic_obstacles(None, t, clear_to_m=5.0, pose=pose)


# --- the camera check when the echo is lost -------------------------------------------

def _picture(objects, path_lines=()):
    cfg = load_config(None)
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    sc = Scenario("t", "", 1.0, user_speed=0.0, objects=list(objects), path_lines=list(path_lines))
    w = SimWorld(sc, cfg, cam)
    pose = Pose(PITCH, 0.0, True)
    frame = w.render(pose)
    w.ground.set_pose(pose)
    h = cfg.mount.camera_height_m - cfg.ultrasonic.below_camera_m
    top = math.radians(cfg.ultrasonic.half_beam_deg) - (PITCH + math.radians(cfg.ultrasonic.mount_pitch_deg))
    return frame, w.ground, h, top


def _post(forward, lateral, height=2.5):
    return SimObject(None, forward, lateral, width=0.15, height=height, colour=(140, 140, 135))


@pytest.mark.parametrize("side", [-1, 1])
def test_a_post_that_left_the_side_of_the_beam_cancels_the_hold(side):
    # post centre 0.5 m out, face 0.425 m: leaves the 30 deg beam about 0.75 m ahead
    frame, g, h, top = _picture([_post(0.78, side * 0.5)])
    v = classify_exit(frame, g, math.hypot(0.78, 0.425), h, top)
    assert v.side, v


def test_an_awning_that_left_the_top_of_the_beam_keeps_the_hold():
    frame, g, h, top = _picture([SimObject(None, 1.2, 0.0, width=1.2, height=0.4, bottom=1.62)])
    v = classify_exit(frame, g, math.hypot(1.2, 1.62 - h), h, top)
    assert not v.side and v.awning_support >= 0.5


def test_pillars_beside_an_awning_keep_the_hold():
    frame, g, h, top = _picture([SimObject(None, 1.0, 0.0, width=2.0, height=0.4, bottom=1.62),
                                 _post(1.0, -0.6, 1.62), _post(1.0, 0.6, 1.62)])
    v = classify_exit(frame, g, math.hypot(1.0, 1.62 - h), h, top)
    assert not v.side


def test_floor_lines_along_the_path_are_not_posts():
    frame, g, h, top = _picture([], path_lines=[-0.6, -0.45, -0.3, 0.3, 0.45, 0.6])
    for r in (0.8, 1.0, 1.3):
        assert not classify_exit(frame, g, r, h, top).side


def test_no_picture_or_a_dark_one_keeps_the_hold():
    frame, g, h, top = _picture([_post(0.78, 0.5)])
    assert not classify_exit(None, g, 0.9, h, top).side
    assert not classify_exit(frame // 40, g, 0.9, h, top).side


# --- the simulator's ultrasonic -----------------------------------------------------

def test_simulated_ultrasonic_reports_the_slant_range():
    cfg = load_config(None)
    h = cfg.mount.camera_height_m - cfg.ultrasonic.below_camera_m
    axis = PITCH + math.radians(cfg.ultrasonic.mount_pitch_deg)
    beam = math.radians(cfg.ultrasonic.half_beam_deg)
    post = _post(1.5, 0.5)
    assert SimWorld._echo_range(post, h, axis, beam) == pytest.approx(math.hypot(1.5, 0.425), abs=0.03)
    door = SimObject(None, 2.0, 0.0, width=1.0, height=2.0, visible=False)
    assert SimWorld._echo_range(door, h, axis, beam) == pytest.approx(2.0, abs=0.01)
    assert SimWorld._echo_range(_post(0.5, 0.6), h, axis, beam) is None     # outside the beam


# --- whole walks, both depth modes -------------------------------------------------------

SIDE = ["post_beside_050", "post_beside_070", "post_beside_090", "post_beside_120", "doorway_frames",
        "covered_linkway", "covered_linkway_near_posts"]
HEAD = ["awning", "awning_low", "awning_high", "sign_narrow", "awning_with_pillars",
        "sign_by_lamppost", "awning_over_tactile_strip", "glass_door_framed"]


def _run(name, mode, seed):
    cfg = load_config(None, {"depth": {"mode": mode}})
    sc = copy.deepcopy(scenarios()[name])
    s = SimSession(sc, cfg, seed=seed)
    s.run()
    s.close()
    return s


@pytest.mark.parametrize("mode", ["geometry", "hailo"])
@pytest.mark.parametrize("name", SIDE)
def test_no_stop_beside_the_path(name, mode):
    s = _run(name, mode, seed=2)
    assert not s.metrics.stops and "stop" not in [x for _, _, x in s.audio.events]


@pytest.mark.parametrize("mode", ["geometry", "hailo"])
@pytest.mark.parametrize("name", HEAD)
def test_stop_before_head_height_things(name, mode):
    s = _run(name, mode, seed=2)
    assert s.verdict()[0], s.audio.events
    stops = [m for m in s.metrics.stops if m.true_distance is not None]
    assert stops and stops[0].true_distance > 0.3      # with time to react (0.4 s or more)


@pytest.mark.parametrize("mode", ["geometry", "hailo"])
def test_posts_well_beside_the_path_get_no_ahead_warning(mode):
    for name in ("post_beside_090", "post_beside_120", "covered_linkway"):
        s = _run(name, mode, seed=3)
        assert not [x for _, k, x in s.audio.events if k == "WARNING" and "ahead" in x], name
