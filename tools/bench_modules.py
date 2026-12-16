"""Measure the steps and traffic light modules on harder, realistic cases.

    python tools/bench_modules.py            # both, full set (a few minutes)
    python tools/bench_modules.py steps      # stairs + flat look-alikes only
    python tools/bench_modules.py lights     # traffic light colour, then the zoom
    python tools/bench_modules.py zoom       # far traffic light zoom (modules.light_zoom) only
    python tools/bench_modules.py steps --quick

Steps: walks up to many different staircases and reports how often "steps"
was said, and how far away. Then walks over flat patterns (paving lines,
tactile dots, railing shadows, kerbs, grates) that must never be called steps.

Lights: renders lamps the way a camera sees them (white cores, dim daylight
LEDs, small far lights, loose boxes with sky/trees, vehicle lights) and checks
the colour reading. A wrong colour is counted separately from "unclear":
saying "appears green" for a red light is the dangerous mistake.

Zoom: walks toward a vehicle-size (0.9 m) and a pedestrian-size (0.5 m)
traffic light from 40 m with modules.light_zoom off and on, using a detector
stand-in that misses lights under 12 px (like YOLO), and runs every scenario
with that detector to check the zoom changes nothing else.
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


def _score_lights(pairs):
    """pairs of (truth, reading) -> right, unclear, wrong, dangerous (said green, was not)."""
    right = sum(1 for t, g in pairs if g == t)
    unclear = sum(1 for t, g in pairs if g is None and t is not None)
    wrong = sum(1 for t, g in pairs if g is not None and g != t)
    danger = sum(1 for t, g in pairs if g == "green" and t != "green")
    return right, unclear, wrong, danger


def bench_lights(quick: bool = False, real_dir: str = "") -> dict:
    from soundvision.modules.traffic_light import classify_light

    cases = simscenes.light_cases(200 if quick else 800)
    got = [classify_light(c.crop) for c in cases]
    n = len(cases)
    right, unclear, wrong, danger = _score_lights([(c.truth, g) for c, g in zip(cases, got)])
    print(f"\nTRAFFIC LIGHT COLOUR, stress cases ({n} single-frame crops; 'off' = no lamp lit)")
    print(f"  right: {right} ({100 * right / n:.0f}%), unclear: {unclear} ({100 * unclear / n:.0f}%), "
          f"wrong colour: {wrong} ({100 * wrong / n:.0f}%)")
    print(f"  said 'green' when it was not green: {danger}")
    for attr in ("background", "size_px", "exposure", "housing", "kind", "truth"):
        groups = defaultdict(list)
        for c, g in zip(cases, got):
            groups[getattr(c, attr)].append((c.truth, g))
        cells = []
        for k, v in sorted(groups.items(), key=lambda kv: str(kv[0])):
            r, u, w, d = _score_lights(v)
            cells.append(f"{k if k is not None else 'off'}: {100 * r / len(v):.0f}%" + (f" ({w} wrong)" if w else ""))
        print(f"  by {attr:<10} " + ", ".join(cells))
    shown = 0
    for c, g in zip(cases, got):
        if g is not None and g != c.truth and shown < 10:
            print(f"    WRONG: {c.label} -> {g}")
            shown += 1
    out = {"light_right": right / n, "light_wrong": wrong / n, "light_green_wrong": danger}
    if real_dir:
        out.update(bench_real_lights(real_dir))
    return out


def bench_real_lights(root: str) -> dict:
    """Real crops: the MIT self-driving cars traffic light set (1,484 crops,
    CC BY-SA 4.0), e.g. from github.com/ShashankKumbhare/traffic-light-classifier
    (traffic_light_classifier/__data_subpkg__). Folders: */red, */yellow, */green."""
    import cv2

    from soundvision.modules.traffic_light import classify_light

    pairs = []
    for name, truth in (("red", "red"), ("yellow", "amber"), ("green", "green")):
        for f in sorted(Path(root).glob(f"**/{name}/*")):
            img = cv2.imread(str(f))
            if img is not None:
                pairs.append((truth, classify_light(img)))
    if not pairs:
        print(f"\nno images found under {root}")
        return {}
    right, unclear, wrong, danger = _score_lights(pairs)
    n = len(pairs)
    print(f"\nTRAFFIC LIGHT COLOUR, real crops ({n})")
    print(f"  right: {right} ({100 * right / n:.1f}%), unclear: {unclear} ({100 * unclear / n:.1f}%), "
          f"wrong colour: {wrong}, said green when not green: {danger}")
    return {"real_right": right / n, "real_wrong": wrong}


def bench_zoom(quick: bool = False) -> dict:
    from soundvision.lightcheck import far_light_walk, light_phrases_in_scenarios

    print("\nTRAFFIC LIGHT ZOOM (modules.light_zoom), walking toward a light from 40 m")
    print("  distances are where it really was; detector misses lights under 12 px")
    out = {}
    seeds = [1] if quick else [1, 2, 3]
    for head, kind in ((0.9, "vehicle light, 0.9 m head"), (0.5, "pedestrian signal, 0.5 m head")):
        for colour in ("red", "green"):
            for zoom in (False, True):
                rs = [far_light_walk(zoom, seed=s, head_m=head, light=colour) for s in seeds]

                def med(key):
                    v = sorted(r[key] for r in rs if r[key] is not None)
                    return f"{v[len(v) // 2]:5.1f} m" if v else "  never"
                wrong = sum(1 for r in rs for t in r["said"] if "appears" in t and colour not in t)
                print(f"  {kind:30} {colour:5} zoom {'on ' if zoom else 'off'}: found {med('first_seen_m')}, "
                      f"first said {med('first_said_m')}, colour said {med('first_colour_m')}, "
                      f"detector runs/frame {rs[0]['detector_runs_per_frame']:.2f}, wrong colour {wrong}")
                out[(head, colour, zoom)] = rs
    off, on = light_phrases_in_scenarios(False), light_phrases_in_scenarios(True)
    same = [n for n in off if off[n] == on[n]]
    print(f"  every scenario, frame detector: traffic light phrases the same with the zoom on "
          f"in {len(same)}/{len(off)}")
    for n in off:
        if off[n] != on[n]:
            print(f"    {n}: off {off[n]} / on {on[n]}")
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("which", nargs="?", default="all", choices=["all", "steps", "lights", "zoom"])
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--real", default="", help="folder of real traffic light crops (see bench_real_lights)")
    a = ap.parse_args()
    if a.which in ("all", "steps"):
        bench_steps(a.quick)
    if a.which in ("all", "lights"):
        bench_lights(a.quick, a.real)
    if a.which in ("all", "lights", "zoom"):
        bench_zoom(a.quick)


if __name__ == "__main__":
    main()
