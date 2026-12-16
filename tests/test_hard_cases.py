"""Harder, realistic cases for the steps and traffic light modules.

The scenario tests (test_behaviour.py) use the simulator's perfect stairs and
perfect lamps. These use soundvision/simscenes.py, which adds what goes wrong
outside. Full numbers: python tools/bench_modules.py
"""
import pytest

from soundvision.simscenes import GroundScene, approach

# --- steps ---------------------------------------------------------------------

STAIRS = [
    # (why this case matters, scene)
    ("square-on, clear", GroundScene("stairs", contrast=60)),
    ("plain concrete, faint edges", GroundScene("stairs", contrast=12, seed=1)),
    ("met at 30 degrees", GroundScene("stairs", contrast=35, yaw_deg=30, seed=2)),
    ("met at -20 degrees, faint", GroundScene("stairs", contrast=20, yaw_deg=-20, seed=3)),
    ("narrow flight, off to one side", GroundScene("stairs", contrast=35, width=1.0, lateral=0.25, seed=4)),
    ("nosing strips on every step", GroundScene("stairs", contrast=35, nosing=True, seed=5)),
    ("steep HDB-style steps", GroundScene("stairs", contrast=35, riser=0.175, tread=0.26, seed=6)),
    ("shallow outdoor steps", GroundScene("stairs", contrast=35, riser=0.12, tread=0.35, seed=7)),
    ("tilt sensor 2 deg off", GroundScene("stairs", contrast=35, pitch_err_deg=2.0, seed=8)),
    ("tilt sensor -2 deg off", GroundScene("stairs", contrast=35, pitch_err_deg=-2.0, seed=9)),
    ("motion blur and noise", GroundScene("stairs", contrast=20, blur=5, noise=12, seed=10)),
]

FLAT = [
    ("paving lines every 30 cm", GroundScene("lines", start=2.0, spacing=0.30, contrast=35)),
    ("paving lines every 25 cm, tilt -2", GroundScene("lines", start=1.5, spacing=0.25, contrast=60,
                                                       pitch_err_deg=-2.0, seed=1)),
    ("lines every 45 cm, tilt +2", GroundScene("lines", start=2.0, spacing=0.45, contrast=35,
                                                pitch_err_deg=2.0, seed=2)),
    ("lines at an angle", GroundScene("lines", start=2.0, spacing=0.40, contrast=35, yaw_deg=20, seed=3)),
    ("tactile warning dots", GroundScene("dots", start=2.0, contrast=35, seed=4)),
    ("railing shadow stripes", GroundScene("rail_shadow", start=1.5, contrast=35, seed=5)),
    ("kerb", GroundScene("kerb", start=2.5, contrast=40, seed=6)),
    ("drain grate", GroundScene("grate", start=2.0, contrast=35, seed=7)),
]


@pytest.mark.parametrize("why,scene", STAIRS, ids=[w for w, _ in STAIRS])
def test_stairs_announced_in_time(why, scene):
    first, _ = approach(scene)
    assert first is not None, f"steps not announced: {why}"
    # At walking pace (1.2 m/s) this leaves at least about 0.75 s.
    assert first >= 0.9, f"steps announced too late ({first:.2f} m): {why}"


@pytest.mark.parametrize("why,scene", FLAT, ids=[w for w, _ in FLAT])
def test_flat_patterns_not_called_steps(why, scene):
    _, hits = approach(scene)
    assert not hits, f"flat pattern called steps at {hits[0]:.2f} m: {why}"


# --- traffic lights ----------------------------------------------------------------

import numpy as np  # noqa: E402

from soundvision.config import ModuleConfig  # noqa: E402
from soundvision.modules.traffic_light import TrafficLightModule, classify_light  # noqa: E402
from soundvision.simscenes import light_cases, render_light  # noqa: E402
from soundvision.types import TRAFFIC_LIGHT_ID, Detection  # noqa: E402

LIGHTS = [
    # (why, truth, kind, background, size_px, exposure, housing, margin, allowed readings)
    ("red man, trees in a loose box", "red", "pedestrian", "trees", 40, "white core", "dark", 0.3, {"red"}),
    ("green man, blue sky behind", "green", "pedestrian", "blue sky", 40, "white core", "dark", 0.3, {"green", None}),
    ("green man, white over-exposed core", "green", "pedestrian", "none", 64, "white core", "dark", 0.0, {"green"}),
    ("dim daylight red LED", "red", "pedestrian", "white sky", 40, "dim", "washed out", 0.2, {"red", None}),
    ("amber vehicle light", "amber", "vehicle", "building", 40, "saturated", "dark", 0.2, {"amber"}),
    ("green lamp with red signage in the box", "green", "pedestrian", "red signage", 40, "white core", "dark", 0.4,
     {"green", None}),
    ("unlit head in front of trees", None, "pedestrian", "trees", 40, "white core", "dark", 0.3, {None}),
    ("tiny far red light (12 px)", "red", "pedestrian", "none", 12, "white core", "dark", 0.0, {"red", None}),
]


@pytest.mark.parametrize("case", LIGHTS, ids=[c[0] for c in LIGHTS])
def test_light_colour_hard_cases(case):
    why, truth, kind, bg, size, exposure, housing, margin, allowed = case
    rng = np.random.default_rng(3)
    for _ in range(5):                       # five different renders of the same situation
        got = classify_light(render_light(truth, kind, bg, size, exposure, housing, margin, rng))
        assert got in allowed, f"{why}: read {got!r}"


def test_light_colour_never_says_green_wrongly():
    cases = light_cases(400, seed=5)
    got = [classify_light(c.crop) for c in cases]
    false_green = [c.label for c, g in zip(cases, got) if g == "green" and c.truth != "green"]
    assert not false_green, f"said green for: {false_green[:5]}"
    wrong = sum(1 for c, g in zip(cases, got) if g is not None and g != c.truth)
    right = sum(1 for c, g in zip(cases, got) if g == c.truth)
    assert wrong <= 0.02 * len(cases)
    assert right >= 0.65 * len(cases)


class _Track:
    def __init__(self, box):
        self.class_id = TRAFFIC_LIGHT_ID
        self.det = Detection(box=box, score=0.9, class_id=TRAFFIC_LIGHT_ID)


def _frame_with(crop, W=640, H=480, x=300, y=80):
    frame = np.full((H, W, 3), 60, np.uint8)
    h, w = crop.shape[:2]
    frame[y:y + h, x:x + w] = crop
    return frame, _Track((x, y, x + w, y + h))


def test_light_module_waits_for_red_to_clear_before_green():
    rng = np.random.default_rng(1)
    mod = TrafficLightModule(ModuleConfig())
    red = render_light("red", "pedestrian", "none", 64, "white core", "dark", 0.0, rng)
    green = render_light("green", "pedestrian", "none", 64, "white core", "dark", 0.0, rng)
    said = []
    t = 0.0
    # red for 10 frames, then one green, one red flicker, then green for 10 frames
    for crop in [red] * 10 + [green, red] + [green] * 10:
        frame, tr = _frame_with(crop)
        ev = mod.update([tr], frame, t)
        if ev:
            said.append((round(t, 2), ev.fragments[-1]))
        t += 1 / 15
    words = [w for _, w in said]
    assert words == ["appears red", "appears green"], said
    # green only once the last red reading is 3+ frames back
    assert said[1][0] >= round(14 / 15, 2)


# --- second look for far-away traffic lights -------------------------------------

from soundvision.audio.system import RecordingAudio  # noqa: E402
from soundvision.config import Config  # noqa: E402
from soundvision.detector import Detector, letterbox  # noqa: E402
from soundvision.geometry import CameraModel  # noqa: E402
from soundvision.pipeline import Pipeline  # noqa: E402
from soundvision.sensors.imu import PoseSource  # noqa: E402


class _SmallObjectBlindDetector(Detector):
    """Stands in for YOLO: finds the bright traffic light only when it is at
    least 12 px tall after the image is fitted to the 640 x 640 input."""

    def __init__(self):
        self.calls = 0

    def detect(self, frame_bgr):
        self.calls += 1
        _, scale, _ = letterbox(frame_bgr, (640, 640))
        ys, xs = np.nonzero(frame_bgr[..., 2] > 200)          # the lit red lamp
        if ys.size == 0:
            return []
        x1, x2, y1, y2 = xs.min() - 2, xs.max() + 3, ys.min() - 1, ys.max() + 6
        if (y2 - y1) * scale < 12:
            return []
        return [Detection(box=(float(x1), float(y1), float(x2), float(y2)), score=0.8,
                          class_id=TRAFFIC_LIGHT_ID)]


def _far_light_frame():
    frame = np.full((480, 640, 3), 90, np.uint8)
    frame[150:159, 330:335] = (30, 30, 30)                    # 5 x 9 px signal head
    frame[151:154, 331:334] = (60, 40, 255)                   # lit red lamp at the top
    return frame


def _pipe(zoom: bool):
    cfg = Config()
    cfg.modules.light_zoom = zoom
    cfg.modules.light_zoom_every = 1
    cfg.system.log_alerts = False
    det = _SmallObjectBlindDetector()
    cam = CameraModel(640, 480, 120.0)
    pipe = Pipeline(cfg, cam, det, RecordingAudio(), PoseSource(cfg.mount), 0.0, read_hw=False)
    return pipe, det


def test_light_zoom_finds_a_light_too_small_for_the_main_pass():
    frame = _far_light_frame()
    pipe, det = _pipe(zoom=False)
    res = pipe.step(frame, 0.0)
    assert not [d for d in res.detections if d.class_id == TRAFFIC_LIGHT_ID]
    assert det.calls == 1                                     # off: no extra detector run

    pipe, det = _pipe(zoom=True)
    res = pipe.step(frame, 0.0)
    lights = [d for d in res.detections if d.class_id == TRAFFIC_LIGHT_ID]
    assert det.calls == 2
    assert len(lights) == 1
    x1, y1, x2, y2 = lights[0].box                            # back in full-frame pixels
    assert abs(x1 - 329) <= 1 and abs(y1 - 150) <= 1 and abs(x2 - 336) <= 1 and abs(y2 - 159) <= 1


def test_light_zoom_does_not_duplicate_a_light_already_found():
    from soundvision.pipeline import merge_light_detections
    a = Detection(box=(100, 50, 110, 70), score=0.9, class_id=TRAFFIC_LIGHT_ID)
    b = Detection(box=(101, 51, 111, 71), score=0.8, class_id=TRAFFIC_LIGHT_ID)
    c = Detection(box=(300, 50, 310, 70), score=0.8, class_id=TRAFFIC_LIGHT_ID)
    merged = merge_light_detections([a], [b, c])
    assert [d.box for d in merged] == [a.box, c.box]


# --- rear radar mounting (simulator) ------------------------------------------------

from soundvision.config import load_config  # noqa: E402
from soundvision.sim import RearObject, Scenario, SimWorld  # noqa: E402
from soundvision.simsession import SimSession  # noqa: E402


def _rear_world(pitch_down: float, obj: RearObject) -> SimWorld:
    cfg = load_config(None)
    cfg.radar.mount_height_m, cfg.radar.mount_pitch_deg = 1.40, pitch_down
    sc = Scenario("t", "", duration=1.0, user_speed=0.0, rear=[obj])
    return SimWorld(sc, cfg, CameraModel(640, 480, 120.0))


def test_radar_sees_only_inside_its_up_down_coverage():
    # LD2450: +-35 deg up/down. A low object 1 m behind sits at -35..-54 deg.
    low = RearObject(distance=1.0, lateral=0.0, closing=0.0, bottom=0.0, height=0.4)
    assert _rear_world(0.0, low).radar_targets() == []          # aimed level: below the beam
    assert len(_rear_world(25.0, low).radar_targets()) == 1     # aimed 25 deg down: inside


def test_walking_arms_do_not_trigger_rear_alerts_at_the_casing_mount():
    cfg = load_config(None)                                     # pod 1.40 m, aimed 5 deg up
    sc = Scenario("walk", "Walking, nothing behind.", duration=10.0, user_speed=1.3,
                  forbid=["approaching from behind"])
    s = SimSession(sc, cfg, seed=1).run()
    ok, _, present = s.verdict()
    assert ok, present


def test_person_stepping_in_from_the_side_edge_is_not_a_stop():
    # A person 2.5 m ahead walks in from outside the picture. Their box grows as
    # more of them comes into view; that must not read as rushing toward the user.
    # A camera turned to portrait (narrow sideways view) shows this most clearly.
    import copy
    from soundvision.sim import scenarios
    cfg = load_config(None)
    cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg = 360, 640, 107.0
    sc = copy.deepcopy(scenarios()["person_passing"])
    s = SimSession(sc, cfg, seed=1).run()
    ok, missing, present = s.verdict()
    assert ok, (missing, present)
