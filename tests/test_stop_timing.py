"""Head-height "stop" in time: awnings, signs and branches meet the device's
own rule (alerts.urgent_ttc_s / urgent_distance_m) like a pole or a glass door,
at walking speeds from 0.6 to 1.4 m/s (README, Known limits)."""
import copy
import math

import pytest

from soundvision.config import Config, load_config
from soundvision.geometry import CameraModel, GroundModel
from soundvision.perception import SceneBuilder
from soundvision.sim import SimSpecs, scenarios
from soundvision.simsession import SimSession
from soundvision.types import Pose

PITCH = math.radians(16.0)
POSE = Pose(PITCH, 0.0, True)


def _builder():
    cfg = Config()
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    g = GroundModel(cam, cfg.mount.camera_height_m)
    g.set_pose(POSE)
    return SceneBuilder(cfg, g, (cam.height, cam.width))


def _walk(name, mode, speed=None, seed=1, specs=None):
    cfg = load_config(None, {"depth": {"mode": mode}})
    base = scenarios()[name]
    sc = copy.deepcopy(base)
    sc.pitch_deg = cfg.mount.nominal_pitch_deg
    if speed is not None:
        sc.duration = base.duration * base.user_speed / speed
        sc.user_speed = speed
    s = SimSession(sc, cfg, seed=seed, specs=specs)
    s.run()
    s.close()
    return s


# --- each reading is used once -------------------------------------------------------

def test_a_reading_repeated_on_later_frames_is_moved_on_not_taken_as_new():
    b = _builder()
    t = 0.0
    for k in range(10):                        # closing at 0.8 m/s, a reading every 0.1 s
        t = k * 0.1
        b.ultrasonic_obstacles(1.6 - 0.08 * k, t, pose=POSE, reading_t=t)
    # the same reading, seen again two frames later: the thing is now nearer
    later = b.ultrasonic_obstacles(1.6 - 0.08 * 9, t + 0.13, pose=POSE, reading_t=t)
    assert later[0].forward_m == pytest.approx(1.6 - 0.08 * 9 - 0.8 * 0.13, abs=0.03)
    times = [p[0] for p in b._us_history]
    assert times[-1] == t and len(set(times)) == len(times)   # not added again


def test_readings_that_stop_coming_mean_the_echo_was_lost():
    """Some sensors send nothing when no echo comes back. The newest reading
    then still looks fresh for ultrasonic.stale_s (0.5 s); the hold must start
    after ultrasonic.lost_after_s instead."""
    b = _builder()
    t = 0.0
    for k in range(10):
        t = k * 0.1
        b.ultrasonic_obstacles(1.6 - 0.08 * k, t, pose=POSE, reading_t=t)
    last = 1.6 - 0.08 * 9
    out = b.ultrasonic_obstacles(last, t + Config().ultrasonic.lost_after_s + 0.05, pose=POSE, reading_t=t)
    assert len(out) == 1 and out[0].held
    assert out[0].forward_m < last - 0.25       # moved on at walking speed, not stuck


def test_a_farther_echo_taking_over_does_not_reset_the_held_distance():
    """A sign leaves the top of the beam while a lamp post beside it still echoes
    a little further away: the sign's distance keeps shrinking at walking speed."""
    b = _builder()
    t = 0.0
    for k in range(10):
        t = k * 0.1
        b.ultrasonic_obstacles(1.6 - 0.08 * k, t, pose=POSE, reading_t=t)
    sign = 1.6 - 0.08 * 9
    t += 0.1
    out = b.ultrasonic_obstacles(sign + 0.03, t, pose=POSE, reading_t=t)      # lamp post, just further
    t += 0.1
    out = b.ultrasonic_obstacles(sign + 0.02, t, pose=POSE, reading_t=t)      # ...closing slowly
    held = [o for o in out if o.held]
    assert held and held[0].forward_m < sign - 0.1


def test_settings_for_a_lost_echo():
    uc = Config().ultrasonic
    assert 0.15 <= uc.lost_after_s < uc.stale_s
    assert 0.06 < uc.exit_jump_m <= 0.15


# --- whole walks -----------------------------------------------------------------------

HEAD = ["awning", "awning_high", "sign_020", "sign_020_by_lamppost", "branch_over_path"]


@pytest.mark.parametrize("mode", ["geometry", "hailo"])
@pytest.mark.parametrize("speed", [0.6, 1.0, 1.4])
@pytest.mark.parametrize("name", HEAD + ["pole_in_path", "glass_door"])
def test_stop_comes_in_time_at_walking_speeds(name, speed, mode):
    if name == "awning_high" and mode == "geometry" and speed >= 1.0:
        pytest.xfail("sensor limit: an edge at 1.75 m is nearer than the ground echo for only "
                     "about 0.2 m of walking, one usable reading at 1 m/s (README, Known limits)")
    s = _walk(name, mode, speed)
    late = s.stop_lateness()
    assert late is not None, "no stop"
    assert late <= 0.0, f"stop {late:.2f} m late"


@pytest.mark.parametrize("mode", ["geometry", "hailo"])
@pytest.mark.parametrize("speed", [0.6, 1.4])
@pytest.mark.parametrize("name", ["post_beside_050", "post_beside_070", "doorway_frames",
                                  "covered_linkway_near_posts"])
def test_posts_beside_the_path_still_get_no_stop_at_walking_speeds(name, speed, mode):
    s = _walk(name, mode, speed)
    assert not s.metrics.stops


@pytest.mark.parametrize("name", ["awning", "sign_by_lamppost"])
def test_stop_in_time_when_the_sensor_sends_nothing_without_an_echo(name):
    s = _walk(name, "geometry", specs=SimSpecs(ultra_silent_without_echo=True))
    late = s.stop_lateness()
    assert late is not None and late <= 0.0


def test_the_deadline_is_the_alert_rule():
    s = SimSession(copy.deepcopy(scenarios()["awning"]), Config())
    need, allowance = s.stop_deadline()
    assert need == pytest.approx(0.8)           # urgent_distance_m at walking speed
    assert allowance == pytest.approx(0.8 / 15 + 0.02)
    s.close()


# --- the "stop" rule for people and bicycles in the path ---------------------------------

def _stop_for(source, forward, closing):
    from soundvision.alerts import AlertEngine
    from soundvision.types import Obstacle, Scene, SystemStatus
    o = Obstacle(source, "person" if source == "camera" else "obstacle", forward, 0.0, True,
                 closing_mps=closing, ttc_s=forward / closing, clearance_m=0.0 if source == "camera" else None)
    eng = AlertEngine(Config())
    said = eng.update(Scene(timestamp=0.0, obstacles=[o], free_sides=[], clear_confident=False),
                      SystemStatus(), [], 1.0)[0]
    return any(a.text == "stop" for a in said)


def test_a_person_closing_just_under_the_fast_threshold_gets_stop_early():
    # 1.75 m/s combined (a person walking toward a walking user): no gap between
    # "fast" (2.7 m at 1.8 m/s) and "this close" (0.8 m)
    assert _stop_for("camera", 2.4, 1.75)
    assert _stop_for("camera", 2.65, 1.8)
    assert not _stop_for("camera", 2.4, 1.2)            # slower: later, as before
    assert _stop_for("camera", 1.0, 1.2)


def test_an_echo_keeps_the_plain_distance_rule():
    # a post beside the path echoes from about 0.9 m while the user walks briskly
    assert not _stop_for("ultrasonic", 0.95, 1.4)
    assert _stop_for("ultrasonic", 0.78, 1.4)


def test_person_walking_toward_gets_stop_well_before_contact():
    for mode in ("geometry", "hailo"):
        s = _walk("person_walking_toward", mode)
        st = [m for m in s.metrics.stops if m.true_ttc is not None]
        assert st and st[0].true_ttc >= 1.2, mode
