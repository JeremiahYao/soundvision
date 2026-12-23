#!/usr/bin/env python3
"""One-time lens calibration for the wide-angle camera.

1. Print a chessboard with 9 x 6 inner corners (e.g. the OpenCV pattern) and
   measure one square in millimetres.
2. Run:  python tools/calibrate_camera.py --square-mm 25
3. Hold the board at different angles and distances, covering the corners of
   the picture too. Press SPACE to keep a view (about 15-20), then Q to finish.

The result goes to calibration/camera.yaml, which SoundVision loads at start-up
so distances are right even near the edges of the wide lens.
Run it on the Pi with a screen attached, or over VNC.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from soundvision.capture import make_camera  # noqa: E402
from soundvision.config import load_config  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cols", type=int, default=9, help="inner corners across")
    ap.add_argument("--rows", type=int, default=6, help="inner corners down")
    ap.add_argument("--square-mm", type=float, required=True)
    ap.add_argument("--out", default="calibration/camera.yaml")
    ap.add_argument("--verbose", action="store_true", help="also show libcamera's INFO and WARN lines")
    args = ap.parse_args()
    from soundvision.capture import set_libcamera_verbose
    set_libcamera_verbose(args.verbose)

    import cv2

    cfg = load_config("config.yaml")
    cam = make_camera(cfg.camera).start()
    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square_mm / 1000.0
    obj_pts, img_pts = [], []
    size = None
    print("SPACE = keep this view, Q = finish")
    while True:
        frame, _ = cam.latest(1.0)
        if frame is None:
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        found, corners = cv2.findChessboardCorners(gray, pattern,
                                                   cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        view = frame.copy()
        if found:
            cv2.drawChessboardCorners(view, pattern, corners, found)
        cv2.putText(view, f"kept {len(obj_pts)}", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.imshow("calibrate", view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord(" ") and found:
            corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                                       (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
            obj_pts.append(objp)
            img_pts.append(corners)
            print(f"kept view {len(obj_pts)}")
        elif key == ord("q"):
            break
    cam.stop()
    cv2.destroyAllWindows()
    if len(obj_pts) < 8:
        print("need at least 8 views")
        return 1
    rms, K, dist, _, _ = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)
    print(f"RMS reprojection error: {rms:.3f} px (under 0.5 is good)")
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    fs = cv2.FileStorage(args.out, cv2.FILE_STORAGE_WRITE)
    fs.write("image_width", size[0])
    fs.write("image_height", size[1])
    fs.write("camera_matrix", K)
    fs.write("dist_coeffs", dist)
    fs.release()
    print(f"saved {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
