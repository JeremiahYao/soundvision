"""Measure the steps and traffic light modules on harder, realistic cases.

    python tools/bench_modules.py            # both, full set (a few minutes)
    python tools/bench_modules.py steps      # stairs + flat look-alikes only
    python tools/bench_modules.py lights     # traffic light colour only
    python tools/bench_modules.py steps --quick

Steps: walks up to many different staircases and reports how often "steps"
was said, and how far away. Then walks over flat patterns (paving lines,
tactile dots, railing shadows, kerbs, grates) that must never be called steps.

Lights: renders lamps the way a camera sees them (white cores, dim daylight
LEDs, small far lights, loose boxes with sky/trees, vehicle lights) and checks
the colour reading. A wrong colour is counted separately from "unclear":
saying "appears green" for a red light is the dangerous mistake.
"""
from __future__ import annotations

import argparse
import statistics
import sys
from collections import defaultdict
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from soundvision import simscenes  # noqa: E402


def _run(sc):
    first, hits = simscenes.approach(sc)
    return sc, first, hits


def bench_steps(quick: bool = False) -> dict:
    n = 40 if quick else 160
    stairs = simscenes.stair_cases(n)
    flats = simscenes.flat_cases(n)
    with Pool() as pool:
        s_res = pool.map(_run, stairs)
        f_res = pool.map(_run, flats)

    found = [f for _, f, _ in s_res if f is not None]
    early = [f for f in found if f >= 1.5]
    print(f"\nSTAIRS ({len(stairs)} approaches from 5 m)")
    print(f"  announced:            {len(found)}/{len(stairs)} ({100 * len(found) / len(stairs):.0f}%)")
    print(f"  announced at >= 1.5 m: {len(early)}/{len(stairs)} ({100 * len(early) / len(stairs):.0f}%)")
    if found:
        print(f"  distance when announced: median {statistics.median(found):.2f} m, "
              f"min {min(found):.2f} m, max {max(found):.2f} m")
    for factor in ("contrast", "yaw_deg", "width", "pitch_err_deg", "blur", "nosing"):
        groups = defaultdict(list)
        for sc, f, _ in s_res:
            key = abs(getattr(sc, factor)) if factor == "yaw_deg" else getattr(sc, factor)
            groups[key].append(f is not None)
        cells = ", ".join(f"{k}: {100 * sum(v) / len(v):.0f}% of {len(v)}" for k, v in sorted(groups.items()))
        print(f"  by {factor:<14} {cells}")

    false = [(sc, hits) for sc, _, hits in f_res if hits]
    print(f"\nFLAT LOOK-ALIKES ({len(flats)} walks; must stay silent)")
    print(f"  wrongly called steps: {len(false)}/{len(flats)} ({100 * len(false) / len(flats):.0f}%)")
    by_kind = defaultdict(lambda: [0, 0])
    for sc, _, hits in f_res:
        by_kind[sc.kind][0] += bool(hits)
        by_kind[sc.kind][1] += 1
    print("  by kind:        " + ", ".join(f"{k}: {a}/{b}" for k, (a, b) in sorted(by_kind.items())))
    for sc, hits in false[:12]:
        print(f"    FALSE: {sc.label()} at {hits[0]:.2f} m")
    return {"stairs_found": len(found) / len(stairs), "stairs_early": len(early) / len(stairs),
            "flat_false": len(false) / len(flats)}


def bench_lights(quick: bool = False) -> dict:
    from soundvision.modules.traffic_light import classify_light

    cases = simscenes.light_cases(150 if quick else 600)
    right = wrong = unclear = 0
    dangerous = 0
    by = defaultdict(lambda: [0, 0, 0])   # right, wrong, unclear
    wrong_examples = []
    for case in cases:
        got = classify_light(case.crop)
        truth = case.truth
        if truth is None:                 # no lamp lit / not readable: must not name a colour
            ok = got is None
            right += ok
            wrong += not ok
            if got == "green":
                dangerous += 1
            by[case.group][0 if ok else 1] += 1
            if not ok:
                wrong_examples.append((case, got))
            continue
        if got == truth:
            right += 1
            by[case.group][0] += 1
        elif got is None:
            unclear += 1
            by[case.group][2] += 1
        else:
            wrong += 1
            by[case.group][1] += 1
            wrong_examples.append((case, got))
            if got == "green" and truth != "green":
                dangerous += 1
    n = len(cases)
    print(f"\nTRAFFIC LIGHT COLOUR ({n} single-frame crops)")
    print(f"  right: {right} ({100 * right / n:.0f}%), unclear: {unclear} ({100 * unclear / n:.0f}%), "
          f"wrong: {wrong} ({100 * wrong / n:.0f}%)")
    print(f"  said 'green' when it was not green: {dangerous}")
    for g, (a, b, c) in sorted(by.items()):
        print(f"    {g:<26} right {a:>3}  wrong {b:>3}  unclear {c:>3}")
    for case, got in wrong_examples[:10]:
        print(f"    WRONG: {case.label} -> {got}")
    return {"light_right": right / n, "light_wrong": wrong / n, "light_green_wrong": dangerous}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("which", nargs="?", default="all", choices=["all", "steps", "lights"])
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    if a.which in ("all", "steps"):
        bench_steps(a.quick)
    if a.which in ("all", "lights"):
        bench_lights(a.quick)


if __name__ == "__main__":
    main()
