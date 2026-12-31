"""Every simulated scenario, seeds 1-5, with the clean camera and with the messy
one (docs/messy_camera_progress.md, step 4). Slow (about 2 minutes each):
`pytest -m "not slow"` leaves them out; CI runs them.

The numbers they hold the code to are the ones measured when this was written
(docs/messy_camera_progress.md has the table): no crash; no "stop" for a
scenario that forbids one; no "stop" later than before the messy camera's
fixes; and no more early "stop"s and repeats than then."""
import copy

import pytest

from soundvision.config import load_config
from soundvision.sim import SimSpecs, scenarios
from soundvision.simsession import SimSession

SEEDS = range(1, 6)


def stop_report(name: str, seed: int, camera: str) -> dict:
    """One scenario's "stop"s, judged against the simulated truth:
    early: the thing in the path was still more than 2.5 s away (or nothing
    was there, or the scenario forbids "stop"); repeat: a "stop" within 3 s of
    the one before; late: metres too close (stop-in-time scenarios)."""
    cfg = load_config(None)
    sc = copy.deepcopy(scenarios()[name])
    sc.pitch_deg = cfg.mount.nominal_pitch_deg
    s = SimSession(sc, cfg, specs=SimSpecs.from_config(cfg, camera), seed=seed, echo=False)
    s.run()
    passed, missing, present = s.verdict()
    s.close()
    st = s.metrics.stops
    forbid = any("stop" in f.lower() for f in sc.forbid)
    late = s.stop_lateness() if sc.stop_in_time else None
    return dict(
        passed=passed, missing=missing, present=present,
        early=sum(1 for m in st if forbid or m.true_distance is None or m.true_ttc is None
                  or m.true_ttc > 2.5),
        repeats=sum(1 for a, b in zip(st, st[1:]) if b.t - a.t < 3.0),
        late=(float("inf") if sc.stop_in_time and late is None else late),
        forbid=forbid, stops=len(st))


def _all(camera: str) -> dict:
    return {(n, seed): stop_report(n, seed, camera) for n in scenarios() for seed in SEEDS}


# The "stop"s that came later than the deadline before the messy camera's
# fixes, and no later now: (scenario, seed) -> metres. step_out_toward seed 3
# (messy): the detector missed the person for two frames running just as
# they stepped into the path; seed 2 (clean): as on main before this work.
LATE_BEFORE = {
    "clean": {("step_out_toward", 2): 0.04},
    "messy": {("step_out_toward", 3): 0.16},
}
# Early "stop"s and repeats before -> now, over all scenarios and seeds 1-5.
MOST = {
    "clean": dict(early=0, repeats=0),         # before: 0 and 0
    "messy": dict(early=5, repeats=2),         # before: 11 and 4
}


@pytest.mark.slow
@pytest.mark.parametrize("camera", ["clean", "messy"])
def test_every_scenario_seeds_1_to_5(camera):
    res = _all(camera)                         # a crash fails the test here
    for (n, seed), r in res.items():
        if r["forbid"]:
            assert r["stops"] == 0, f"{n} seed {seed}: \"stop\" where it is forbidden"
        if r["late"] is not None:
            allowed = LATE_BEFORE[camera].get((n, seed), 0.0)
            assert r["late"] <= allowed + 1e-6, f"{n} seed {seed}: \"stop\" {r['late']:.2f} m late"
    early = sum(r["early"] for r in res.values())
    repeats = sum(r["repeats"] for r in res.values())
    assert early <= MOST[camera]["early"], early
    assert repeats <= MOST[camera]["repeats"], repeats
    if camera == "clean":
        failed = sorted(k for k, r in res.items() if not r["passed"])
        assert failed == [("step_out_toward", 2)], failed
