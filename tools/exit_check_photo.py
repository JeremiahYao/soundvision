#!/usr/bin/env python3
"""Try the ultrasonic exit check (soundvision/exitcheck.py) on a real photo.

When the ultrasonic echo of something the user is walking toward disappears,
the device asks the camera whether it left the beam through the side (a post
beside the path: no "stop") or the top (an awning, sign or branch at head
height: "stop"). This runs that check on a photo taken the way the device
sees, prints the decision and saves a copy of the photo with the strips it
looked at drawn on. README, "Testing the exit check on photos", explains how
to take the photos.

    python tools/exit_check_photo.py awning.jpg --range 1.1
    python tools/exit_check_photo.py post.jpg --range 1.0 --height 1.28 --tilt 18 --fov 80

--range is the straight-line distance from the phone to the nearest point of
the thing (tape measure from the lens to the awning's lower front edge, or to
the post's nearest face), in metres: what the ultrasonic sensor measures. The
check assumes the echo was lost at that distance. Take the photo where that
happens: an awning at forehead height leaves the beam at about 1.0-1.2 m, a
post 0.5-0.7 m beside the path at about 0.9-1.3 m.
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from soundvision.config import load_config  # noqa: E402
from soundvision.exitcheck import AWNING_SUPPORT, POST_SUPPORT, classify_exit  # noqa: E402
from soundvision.geometry import CameraModel, GroundModel  # noqa: E402
from soundvision.types import Pose  # noqa: E402

LONG_SIDE = 640          # the device's picture is 360 x 640


def check_photo(path: str, range_m: float, height_m: float, tilt_deg: float, fov_deg: float,
                cfg=None, out_path: str = None):
    """Returns (verdict, annotated picture). The photo is scaled so its long
    side is 640 pixels, like the device's picture."""
    import cv2

    cfg = cfg or load_config(None)
    img = cv2.imread(path)
    if img is None:
        raise SystemExit(f"cannot read {path}")
    h, w = img.shape[:2]
    k = LONG_SIDE / max(h, w)
    img = cv2.resize(img, (int(round(w * k)), int(round(h * k))), interpolation=cv2.INTER_AREA)
    cam = CameraModel(img.shape[1], img.shape[0], fov_deg)
    ground = GroundModel(cam, height_m)
    pitch = math.radians(tilt_deg)
    ground.set_pose(Pose(pitch, 0.0, True))
    uc = cfg.ultrasonic
    top_edge = max(0.0, math.radians(uc.half_beam_deg) - (pitch + math.radians(uc.mount_pitch_deg)))
    trace = []
    verdict = classify_exit(img, ground, range_m, height_m - uc.below_camera_m, top_edge, trace)

    out = img.copy()
    best_post = max((t for t in trace if t[0] == "post"), key=lambda t: t[4], default=None)
    best_top = max((t for t in trace if t[0] == "awning"), key=lambda t: t[4], default=None)
    for kind, _, p0, p1, sup in trace:
        if kind == "post":
            colour = (0, 200, 0) if sup >= POST_SUPPORT else (0, 200, 255) if sup >= 0.4 else (60, 60, 220)
        else:
            colour = (255, 120, 0) if sup >= AWNING_SUPPORT else (160, 110, 80)
        cv2.line(out, tuple(int(round(x)) for x in p0), tuple(int(round(x)) for x in p1), colour, 1)
    for t, colour in ((best_post, (0, 255, 0)), (best_top, (255, 160, 0))):
        if t is not None:
            cv2.line(out, tuple(int(round(x)) for x in t[2]), tuple(int(round(x)) for x in t[3]), colour, 3)
    lines = ["NO STOP: post beside the path" if verdict.side else f"KEEP STOP: {verdict.reason}",
             f"post {verdict.post_support:.2f} (needs {POST_SUPPORT}) {verdict.post_where}",
             f"overhead {verdict.awning_support:.2f} (keeps stop from {AWNING_SUPPORT})"]
    for i, text in enumerate(lines):
        y = 18 + 18 * i
        cv2.putText(out, text, (6, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, text, (6, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    if out_path:
        cv2.imwrite(out_path, out)
    return verdict, out


def main(argv=None) -> int:
    cfg = load_config(None)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("photo")
    ap.add_argument("--range", type=float, required=True,
                    help="straight-line distance from the lens to the nearest point of the awning, "
                         "sign, branch or post (m)")
    ap.add_argument("--height", type=float, default=cfg.mount.camera_height_m,
                    help="height of the phone's lens above the ground (m), default %(default)s")
    ap.add_argument("--tilt", type=float, default=cfg.mount.nominal_pitch_deg,
                    help="how far the phone was tilted down (degrees), default %(default)s")
    ap.add_argument("--fov", type=float, default=79.0,
                    help="diagonal field of view of the phone camera (degrees); about 79 for a "
                         "main camera (26 mm equivalent), about 108 for an ultra-wide. Default %(default)s")
    ap.add_argument("--out", help="where to save the marked-up copy (default: <photo>_exitcheck.jpg)")
    a = ap.parse_args(argv)
    out_path = a.out or str(Path(a.photo).with_name(Path(a.photo).stem + "_exitcheck.jpg"))
    v, _ = check_photo(a.photo, a.range, a.height, a.tilt, a.fov, cfg, out_path)
    print("Decision:", "NO STOP (post beside the path: the hold is dropped)" if v.side
          else f"KEEP STOP ({v.reason})")
    print(f"  post edge where a side post would be: {v.post_support:.2f} (needs {POST_SUPPORT}) "
          f"{v.post_where}")
    print(f"  strongest overhead edge piece:        {v.awning_support:.2f} "
          f"(from {AWNING_SUPPORT} it keeps the stop)")
    print(f"Saved {out_path}: post strips green (clear) / yellow / red, overhead strips blue,")
    print("the strongest of each drawn thick.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
