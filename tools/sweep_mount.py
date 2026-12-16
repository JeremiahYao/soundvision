"""Find the best mounting angles for the casing by sweeping them in the simulator.

    python tools/sweep_mount.py camera        # camera tilt x lens height (about 20 min)
    python tools/sweep_mount.py ultrasonic    # ultrasonic tilt relative to the camera
    python tools/sweep_mount.py radar         # rear radar tilt and height
    python tools/sweep_mount.py camera --quick
    python tools/sweep_mount.py camera --camera imx219-120   # the old camera
    python tools/sweep_mount.py ultrasonic --camera-tilt 17

--camera picks the camera model (default: Camera Module 3 Wide, portrait).

Camera: for each tilt (degrees below horizontal when worn upright) and lens
height, runs every simulator scenario, extra head-height and waist-height
obstacle tests (with and without the AI HAT depth model), the harder stairs
bench, and the view geometry: how close the ground is seen, how close a
head-height obstacle is seen, and whether a far traffic light stays in frame.
The ultrasonic is held level during the camera sweep so it doesn't mix in.

Results are printed and written to sweep_results/<which>_<camera>.json.
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import statistics
import sys
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from soundvision.config import load_config  # noqa: E402
from soundvision.geometry import CameraModel  # noqa: E402
from soundvision.sim import SimObject, scenarios  # noqa: E402
from soundvision.simsession import SimSession  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "sweep_results"
# Lens height is about 0.74 x body height for a chest-worn unit; the radar
# pod high on the upper back (just below the base of the neck) about 0.80 x.
CHEST_RATIO = 0.74
RADAR_RATIO = 0.80


# Cameras the sweep can model: (width, height, diagonal field of view for the
# pinhole model). CM3 Wide: 102 x 67 deg view, read 16:9 and scaled to 640 x 360.
CAMERAS = {"imx219-120": (640, 480, 120.0), "cm3-wide": (640, 360, 107.0),
           "cm3-wide-portrait": (360, 640, 107.0)}
CAMERA = "cm3-wide-portrait"


def make_cfg(height: float, pitch: float, depth: str = "geometry", us_tilt: float = None):
    cfg = load_config(None)
    cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg = CAMERAS[CAMERA]
    cfg.mount.camera_height_m = height
    cfg.mount.user_height_m = round(height / CHEST_RATIO, 2)
    cfg.mount.nominal_pitch_deg = pitch
    cfg.depth.mode = depth
    # ultrasonic axis relative to the camera; default: held level
    cfg.ultrasonic.mount_pitch_deg = -pitch if us_tilt is None else us_tilt
    cfg.ultrasonic.half_beam_deg = 30.0          # A02YYUW datasheet: 60 deg sensing angle
    cfg.radar.mount_height_m = round(RADAR_RATIO * cfg.mount.user_height_m, 2)
    cfg.system.log_alerts = False
    # tilts outside the casing's range are swept on purpose: no "adjust device"
    cfg.mount.pitch_min_deg, cfg.mount.pitch_max_deg = -90.0, 90.0
    return cfg


def probe_scenarios(user_h: float):
    """Walk toward one thing from far away, to measure how far and how close it is seen."""
    base = scenarios()["signboard"]

    def probe(name, desc, obj, start):
        sc = copy.deepcopy(base)
        sc.name, sc.description = name, desc
        sc.user_speed = 0.8
        sc.duration = (start - 0.35) / sc.user_speed
        sc.objects = [obj]
        sc.expect, sc.expect_depth, sc.forbid = [], [], []
        return sc
    return {
        "probe_person": probe("probe_person", "Person standing in the path, from 10 m.",
                              SimObject(0, 10.0, 0.05), 10.0),
        "probe_overhang": probe("probe_overhang", "Awning edge at forehead height, from 8 m.",
                                SimObject(None, 8.0, 0.0, width=1.6, height=0.25, bottom=user_h - 0.12,
                                          colour=(120, 120, 130)), 8.0),
        "probe_bin": probe("probe_bin", "Waist-high bin in the path, from 8 m.",
                           SimObject(None, 8.0, 0.05, width=0.5, height=0.8, bottom=0.0,
                                     colour=(60, 110, 60)), 8.0),
        "probe_pole": probe("probe_pole", "Thin lamp post in the path, from 8 m.",
                            SimObject(None, 8.0, 0.05, width=0.12, height=3.0, bottom=0.0,
                                      colour=(90, 90, 90)), 8.0),
        "probe_glass": probe("probe_glass", "Glass door, from 8 m.",
                             SimObject(None, 8.0, 0.0, width=1.0, height=2.0, visible=False), 8.0),
    }


def _sustained(flags, need=3, window=5):
    """Index of the first frame where `need` of the last `window` flags are set."""
    for i in range(len(flags)):
        if sum(flags[max(0, i - window + 1):i + 1]) >= need:
            return i
    return None


def run_one(args):
    """One scenario run. Standard scenarios: pass/fail. Probes: how far away the
    thing is first seen (camera/depth, and ultrasonic), and how close it is still seen."""
    name, height, pitch, depth, seed, us_tilt = args[:6]
    global CAMERA
    if len(args) > 6:
        CAMERA = args[6]
    cfg = make_cfg(height, pitch, depth, us_tilt)
    sc = scenarios().get(name) or probe_scenarios(cfg.mount.user_height_m)[name]
    sc = copy.deepcopy(sc)
    sc.pitch_deg = pitch
    s = SimSession(sc, cfg, seed=seed)
    rec = []          # (true distance, seen by camera/depth, seen by ultrasonic, distance error)

    def on_frame(world, pipe, frame, res, audio):
        if not world.sc.objects:
            return
        o = world.sc.objects[0]
        true_d = o.forward
        cam = us = False
        err = None
        close = lambda f: abs(f - true_d) <= 0.35 * true_d + 0.3  # noqa: E731
        for ob in res.scene.obstacles:
            if not ob.in_corridor or ob.behind or not close(ob.forward_m):
                continue
            if ob.source in ("camera", "depth"):
                cam = True
                err = ob.forward_m - true_d
            elif ob.source == "ultrasonic" and not ob.held:
                us = True          # a real reading, not one held after it left the beam
        # The scene merges a camera/depth obstacle with the ultrasonic reading of
        # the same thing, so also look at what the camera and depth check saw.
        dc = res.depth.corridor if res.depth is not None and res.depth.valid else None
        if dc is not None and close(dc.forward_m):
            cam, err = True, dc.forward_m - true_d
        for tr in res.tracks:
            if tr.class_id is not None and tr.class_id == o.class_id and abs(tr.last_seen - world.t) < 1e-6:
                cam = True
        rec.append((true_d, cam, us, err))
    s.run(on_frame=on_frame if name.startswith("probe_") else None)
    ok, missing, present = s.verdict()
    out = dict(name=name, height=height, pitch=pitch, depth=depth, seed=seed, us_tilt=us_tilt,
               ok=ok, missing=missing, present=present)
    if name.startswith("probe_") and rec:
        i = _sustained([r[1] for r in rec])
        out["cam_first_m"] = round(rec[i][0], 2) if i is not None else None
        seen = [r[0] for r in rec if r[1]]
        out["cam_last_m"] = round(min(seen), 2) if seen else None
        j = _sustained([r[2] for r in rec])
        out["us_first_m"] = round(rec[j][0], 2) if j is not None else None
        us_seen = [r[0] for r in rec if r[2]]
        out["us_last_m"] = round(min(us_seen), 2) if us_seen else None
        errs = [abs(r[3]) / r[0] for r in rec if r[3] is not None and 1.0 <= r[0] <= 3.0]
        out["cam_err_1_3m"] = round(statistics.median(errs), 3) if errs else None
    s.close()
    return out


def run_steps(args):
    from soundvision import simscenes
    sc, height, pitch, camera = args
    cfg = load_config(None)
    cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg = CAMERAS[camera]
    first, hits = simscenes.approach(sc, cfg, true_h=height, nominal_pitch=pitch)
    return dict(kind=sc.kind, height=height, pitch=pitch, first=first, false=bool(hits))


def view_geometry(height: float, pitch: float) -> dict:
    """What the camera can see, for this height and tilt."""
    cam = CameraModel(*CAMERAS[CAMERA])
    half_v = math.degrees(math.atan((cam.height / 2) / cam.fy))
    user_h = height / CHEST_RATIO
    low_edge = pitch + half_v                    # bottom of the picture, degrees below horizontal
    top_edge = half_v - pitch                    # top of the picture, degrees above horizontal
    ground_from = height / math.tan(math.radians(low_edge)) if low_edge < 89 else 0.0
    # forehead-height obstacle (bottom at user height - 12 cm): seen from this far on
    head_z = user_h - 0.12 - height
    head_from = head_z / math.tan(math.radians(top_edge)) if top_edge > 0.5 else float("inf")
    # pedestrian signal head, top 3.0 m above ground: closest distance it's whole in frame
    sig_from = (3.0 - height) / math.tan(math.radians(top_edge - 3.0)) if top_edge > 3.5 else float("inf")
    # how many camera rows cover the ground 2-5 m ahead (detail for steps and zebra)
    def row(d):
        return cam.cy + cam.fy * math.tan(math.atan(height / d) - math.radians(pitch))
    rows_2_5 = row(2.0) - row(5.0)
    return dict(half_vfov_deg=round(half_v, 1), ground_seen_from_m=round(ground_from, 2),
                head_height_seen_from_m=round(head_from, 2), signal_whole_from_m=round(sig_from, 1),
                rows_for_ground_2_to_5m=round(rows_2_5, 0), horizon_row=round(cam.cy - cam.fy * math.tan(math.radians(pitch)), 0))


def camera_sweep(quick: bool = False, heights=None, tag: str = "camera", tilts=None) -> list:
    from soundvision import simscenes

    pitches = tilts or [0, 5, 10, 15, 20, 25, 30]
    heights = heights or ([1.15, 1.25, 1.35, 1.45] if not quick else [1.30])
    seeds = [1, 2] if not quick else [1]
    names = list(scenarios().keys())
    jobs = [(n, h, p, "geometry", s, None, CAMERA) for h in heights for p in pitches for n in names for s in seeds]
    jobs += [(n, h, p, d, s, None, CAMERA) for h in heights for p in pitches
             for n, d in (("probe_person", "geometry"), ("probe_overhang", "hailo"),
                          ("probe_bin", "hailo"), ("probe_overhang", "geometry"))
             for s in seeds]
    n_bench = 12 if quick else 40
    stairs = simscenes.stair_cases(n_bench, seed=31)
    flats = simscenes.flat_cases(n_bench, seed=32)
    bench_jobs = [(sc, h, p, CAMERA) for h in heights for p in pitches for sc in stairs + flats]
    print(f"{len(jobs)} scenario runs and {len(bench_jobs)} stairs-bench walks...", flush=True)
    with Pool() as pool:
        runs = pool.map(run_one, jobs, chunksize=4)
        bench = pool.map(run_steps, bench_jobs, chunksize=8)

    def med(rows, key):
        v = [r[key] for r in rows if r.get(key) is not None]
        return round(statistics.median(v), 2) if v else None

    table = []
    for h in heights:
        for p in pitches:
            mine = [r for r in runs if r["height"] == h and r["pitch"] == p]
            main = [r for r in mine if r["name"] in names]
            pick = lambda n, d: [r for r in mine if r["name"] == n and r["depth"] == d]  # noqa: E731
            b = [x for x in bench if x["height"] == h and x["pitch"] == p]
            st = [x for x in b if x["kind"] == "stairs"]
            found = [x["first"] for x in st if x["first"] is not None]
            row = dict(height=h, pitch=p,
                       scenarios_passed=f"{sum(r['ok'] for r in main)}/{len(main)}",
                       failed=sorted({r["name"] for r in main if not r["ok"]}),
                       person_first_m=med(pick("probe_person", "geometry"), "cam_first_m"),
                       person_last_m=med(pick("probe_person", "geometry"), "cam_last_m"),
                       person_err=med(pick("probe_person", "geometry"), "cam_err_1_3m"),
                       overhang_first_m=med(pick("probe_overhang", "hailo"), "cam_first_m"),
                       overhang_last_m=med(pick("probe_overhang", "hailo"), "cam_last_m"),
                       overhang_us_first_m=med(pick("probe_overhang", "geometry"), "us_first_m"),
                       bin_first_m=med(pick("probe_bin", "hailo"), "cam_first_m"),
                       bin_last_m=med(pick("probe_bin", "hailo"), "cam_last_m"),
                       stairs_found=round(len(found) / len(st), 2),
                       stairs_median_m=round(statistics.median(found), 2) if found else None,
                       flat_false=sum(x["false"] for x in b if x["kind"] != "stairs"))
            row.update(view_geometry(h, p))
            table.append(row)
            print(json.dumps(row), flush=True)
    OUT.mkdir(exist_ok=True)
    (OUT / f"{tag}.json").write_text(json.dumps({"rows": table, "runs": runs}, indent=1, default=str))
    return table


def ultrasonic_sweep(quick: bool = False, camera_pitch: float = 17.0, height: float = 1.30) -> list:
    """Ultrasonic beam angle, with the depth model off (it is then the only sensor
    for things YOLO doesn't know). Angles are of the beam's centre line: + = below
    horizontal, - = above. Relative to the camera: beam angle - camera tilt."""
    axes = [-20, -15, -10, -5, 0, 5, 10, 15] if not quick else [-10, 0, 10]
    # also the aims that are a whole number of degrees from the camera's tilt
    # (the casing sets the beam relative to the camera: 5 deg above it today)
    rel = [-21, -16, -10, -5, 0, 5] if not quick else [-5]
    axes = sorted(set(axes) | {round(camera_pitch + r, 1) for r in rel})
    seeds = [1, 2] if not quick else [1]
    probes = ["probe_overhang", "probe_bin", "probe_pole", "probe_glass"]
    # glass_door must warn; doorway and covered_walkway must stay quiet (an
    # upward beam hears door frames and roof beams).
    checks = ["glass_door", "doorway", "covered_walkway"]
    jobs = [(n, height, camera_pitch, "geometry", s, a - camera_pitch, CAMERA)
            for a in axes for n in probes + checks for s in seeds]
    print(f"{len(jobs)} runs...", flush=True)
    with Pool() as pool:
        runs = pool.map(run_one, jobs, chunksize=2)

    def med(rows, key):
        v = [r[key] for r in rows if r.get(key) is not None]
        return round(statistics.median(v), 2) if v else None
    table = []
    for a in axes:
        mine = [r for r in runs if r["us_tilt"] == a - camera_pitch]
        row = dict(beam_axis_deg=a, relative_to_camera_deg=a - camera_pitch)
        for half in (30.0, 25.0):
            low = math.radians(a + half)
            us_h = height - load_config(None).ultrasonic.below_camera_m   # sensor below the lens
            echo = us_h / math.sin(low) if low > math.radians(2) else float("inf")
            row[f"ground_echo_m_beam{int(2 * half)}"] = round(min(echo, 99.0), 2)
        for n in probes:
            rows = [r for r in mine if r["name"] == n]
            row[n.replace("probe_", "") + "_from_m"] = med(rows, "us_first_m")
            row[n.replace("probe_", "") + "_to_m"] = med(rows, "us_last_m")
        for n in checks:
            gd = [r for r in mine if r["name"] == n]
            row[f"{n}_scenario"] = f"{sum(r['ok'] for r in gd)}/{len(gd)}"
        table.append(row)
        print(json.dumps(row), flush=True)
    OUT.mkdir(exist_ok=True)
    (OUT / f"ultrasonic_{CAMERA}_{camera_pitch:g}.json").write_text(json.dumps({"rows": table, "runs": runs}, indent=1, default=str))
    return table


def rear_scenarios():
    from soundvision.sim import RearObject
    base = scenarios()["rear_approach"]

    def rear(name, desc, obj, speed=1.0, duration=4.0, expect=True):
        sc = copy.deepcopy(base)
        sc.name, sc.description, sc.user_speed, sc.duration = name, desc, speed, duration
        sc.rear = [obj] if obj else []
        sc.expect = ["approaching from behind"] if expect else []
        sc.forbid = [] if expect else ["approaching from behind"]
        return sc
    return {
        "rear_runner": rear("rear_runner", "Person running up from behind at 3.5 m/s.",
                            RearObject(6.0, 0.3, 3.5, appear_at=0.5)),
        "rear_cyclist": rear("rear_cyclist", "Bicycle closing at 5 m/s, slightly to one side.",
                             RearObject(6.0, 0.5, 5.0, appear_at=0.5, bottom=0.3, height=1.4)),
        "rear_child": rear("rear_child", "Child, 1.1 m tall, running up at 3 m/s.",
                           RearObject(6.0, 0.2, 3.0, appear_at=0.5, bottom=0.0, height=1.1)),
        "rear_walk_clear": rear("rear_walk_clear", "Walking with nothing behind (arms swinging).",
                                None, speed=1.3, duration=12.0, expect=False),
    }


def run_rear(args):
    name, height, tilt, seed = args
    cfg = load_config(None)
    cfg.mount.user_height_m = 1.75
    cfg.radar.mount_height_m = height
    cfg.radar.mount_pitch_deg = tilt
    cfg.system.log_alerts = False
    sc = rear_scenarios()[name]
    s = SimSession(copy.deepcopy(sc), cfg, seed=seed).run()
    ok, missing, present = s.verdict()
    t_alert = next((t for t, kind, txt in s.audio.events if "behind" in txt.lower()), None)
    out = dict(name=name, height=height, tilt=tilt, seed=seed, ok=ok,
               alerts=sum(1 for _, _, txt in s.audio.events if "behind" in txt.lower()))
    if t_alert is not None and sc.rear:
        r = sc.rear[0]
        d = r.distance - r.closing * (t_alert - r.appear_at)
        out["alert_dist_m"], out["alert_ttc_s"] = round(d, 2), round(d / r.closing, 2)
    s.close()
    return out


def radar_sweep(quick: bool = False) -> list:
    """Radar pod height on the back and tilt (+ = aimed down, - = aimed up)."""
    tilts = [-20, -10, -5, 0, 5, 10, 15, 20] if not quick else [-10, 0, 10]
    # for a 1.75 m user: mid-back (0.71), between the shoulder blades (0.77),
    # top of the back just below the neck (0.83)
    heights = [1.25, 1.35, 1.45] if not quick else [1.40]
    seeds = [1, 2, 3] if not quick else [1]
    names = list(rear_scenarios().keys())
    jobs = [(n, h, t, s) for h in heights for t in tilts for n in names for s in seeds]
    print(f"{len(jobs)} runs...", flush=True)
    with Pool() as pool:
        runs = pool.map(run_rear, jobs, chunksize=2)
    table = []
    for h in heights:
        for t in tilts:
            mine = [r for r in runs if r["height"] == h and r["tilt"] == t]
            row = dict(height=h, tilt_down_deg=t)
            for n in names:
                rs = [r for r in mine if r["name"] == n]
                row[n] = f"{sum(r['ok'] for r in rs)}/{len(rs)}"
                ttc = [r["alert_ttc_s"] for r in rs if r.get("alert_ttc_s") is not None]
                if ttc:
                    row[n + "_warn_s"] = round(statistics.median(ttc), 2)
            row["false_alerts_walking"] = sum(r["alerts"] for r in mine if r["name"] == "rear_walk_clear")
            low = math.radians(35.0 + t)
            row["ground_in_beam_from_m"] = round(h / math.tan(low), 2) if low > 0.02 else None
            table.append(row)
            print(json.dumps(row), flush=True)
    OUT.mkdir(exist_ok=True)
    (OUT / "radar.json").write_text(json.dumps({"rows": table, "runs": runs}, indent=1, default=str))
    return table


def main() -> None:
    global CAMERA
    ap = argparse.ArgumentParser()
    ap.add_argument("which", choices=["camera", "ultrasonic", "radar"])
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--heights", default="", help="lens heights in metres, e.g. 1.15,1.25")
    ap.add_argument("--tilts", default="", help="camera tilts in degrees, e.g. 10,15,20")
    ap.add_argument("--camera", default=CAMERA, choices=sorted(CAMERAS))
    ap.add_argument("--camera-tilt", type=float, default=None,
                    help="ultrasonic sweep: camera tilt (default: config nominal_pitch_deg)")
    a = ap.parse_args()
    CAMERA = a.camera
    if a.which == "camera":
        hs = [float(x) for x in a.heights.split(",") if x]
        ts = [float(x) for x in a.tilts.split(",") if x]
        tag = (f"camera_{CAMERA}" + ("_h" + a.heights.replace(",", "_") if hs else "")
               + ("_t" + a.tilts.replace(",", "_") if ts else ""))
        camera_sweep(a.quick, hs or None, tag, ts or None)
    elif a.which == "ultrasonic":
        tilt = a.camera_tilt if a.camera_tilt is not None else load_config(None).mount.nominal_pitch_deg
        ultrasonic_sweep(a.quick, camera_pitch=tilt)
    else:
        radar_sweep(a.quick)


if __name__ == "__main__":
    main()
