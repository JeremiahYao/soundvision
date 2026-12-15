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
