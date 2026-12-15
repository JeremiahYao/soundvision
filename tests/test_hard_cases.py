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
