"""Camera model and ground-plane geometry.

Coordinate conventions
----------------------
Image: u to the right, v down (pixels).
Camera: x right, y down, z along the optical axis (OpenCV convention).
World (relative to the user): forward, lateral (+ = right), height above ground.

The camera sits camera_height_m above the ground, pitched down by `pitch`
(positive = looking down) and rolled by `roll` (positive = right side down).

For a camera-frame point (X, Y, Z) with the roll already removed:
    forward = Z*cos(p) - Y*sin(p)
    height  = h - (Y*cos(p) + Z*sin(p))
    lateral = X
A ray through normalised image point (xn, yn) meets the ground at
    forward = h / tan(p + atan(yn))   (only when p + atan(yn) > 0).
"""
from __future__ import annotations

import logging
import math
from pathlib import Path
from typing import Optional, Tuple

import numpy as np

from .types import Pose

log = logging.getLogger(__name__)

# Rays closer than this to the horizon give unreliable ground distances.
MIN_GROUND_ANGLE = math.radians(1.5)


class CameraModel:
    """Pinhole intrinsics, optionally with lens distortion from a calibration file."""

    def __init__(self, width: int, height: int, diag_fov_deg: float = 120.0,
                 calibration_file: Optional[str] = None):
        self.width = int(width)
        self.height = int(height)
        self.dist: Optional[np.ndarray] = None
        K = None
        if calibration_file and Path(calibration_file).exists():
            K, self.dist = self._load_calibration(calibration_file)
        if K is None:
            half_diag = math.hypot(self.width, self.height) / 2.0
            f = half_diag / math.tan(math.radians(diag_fov_deg) / 2.0)
            K = np.array([[f, 0.0, self.width / 2.0],
                          [0.0, f, self.height / 2.0],
                          [0.0, 0.0, 1.0]])
        self.K = K
        self.fx = float(K[0, 0])
        self.fy = float(K[1, 1])
        self.cx = float(K[0, 2])
        self.cy = float(K[1, 2])

    def _load_calibration(self, path: str):
        try:
            import cv2
            fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
            K = fs.getNode("camera_matrix").mat()
            dist = fs.getNode("dist_coeffs").mat()
            w = int(fs.getNode("image_width").real() or 0)
            h = int(fs.getNode("image_height").real() or 0)
            fs.release()
            if K is None:
                return None, None
            if w and h and (w, h) != (self.width, self.height):
                sx, sy = self.width / w, self.height / h
                K = K.copy()
                K[0, 0] *= sx
                K[0, 2] *= sx
                K[1, 1] *= sy
                K[1, 2] *= sy
            log.info("camera calibration loaded from %s", path)
            return K, (dist.reshape(-1) if dist is not None else None)
        except Exception as exc:  # pragma: no cover - depends on file contents
            log.warning("could not read camera calibration %s: %s", path, exc)
            return None, None

    @property
    def vfov_rad(self) -> float:
        return 2.0 * math.atan(self.height / 2.0 / self.fy)

    @property
    def hfov_rad(self) -> float:
        return 2.0 * math.atan(self.width / 2.0 / self.fx)

    def normalize(self, u, v):
        """Pixel -> normalised camera coordinates (undistorted when calibrated)."""
        u = np.asarray(u, dtype=np.float64)
        v = np.asarray(v, dtype=np.float64)
        if self.dist is not None and np.any(self.dist):
            import cv2
            pts = np.stack([u.ravel(), v.ravel()], axis=-1).reshape(-1, 1, 2)
            und = cv2.undistortPoints(pts, self.K, self.dist).reshape(-1, 2)
            return und[:, 0].reshape(u.shape), und[:, 1].reshape(v.shape)
        return (u - self.cx) / self.fx, (v - self.cy) / self.fy

    def project_normalized(self, xn, yn):
        """Normalised coordinates -> pixels (no distortion applied)."""
        return np.asarray(xn) * self.fx + self.cx, np.asarray(yn) * self.fy + self.cy


class GroundModel:
    """Converts between image positions and positions on the ground."""

    def __init__(self, camera: CameraModel, camera_height_m: float):
        self.cam = camera
        self.h = float(camera_height_m)
        self.pitch = 0.0
        self.roll = 0.0

    def set_pose(self, pose: Pose) -> None:
        self.pitch = float(pose.pitch_rad)
        self.roll = float(pose.roll_rad)

    # -- roll handling ---------------------------------------------------
    def _unroll(self, xn, yn):
        c, s = math.cos(self.roll), math.sin(self.roll)
        return xn * c - yn * s, xn * s + yn * c

    def _reroll(self, xn, yn):
        c, s = math.cos(-self.roll), math.sin(-self.roll)
        return xn * c - yn * s, xn * s + yn * c

    # -- image -> ground ----------------------------------------------------
    def ground_point(self, u, v) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Where the rays through pixels (u, v) hit the ground.

        Returns (forward, lateral, valid). Rays at or above the horizon are invalid.
        """
        xn, yn = self.cam.normalize(u, v)
        xn, yn = self._unroll(xn, yn)
        angle = self.pitch + np.arctan(yn)
        valid = angle > MIN_GROUND_ANGLE
        denom = yn * math.cos(self.pitch) + math.sin(self.pitch)
        with np.errstate(divide="ignore", invalid="ignore"):
            z = np.where(valid, self.h / np.where(denom > 1e-9, denom, 1e-9), np.nan)
        forward = z * (math.cos(self.pitch) - yn * math.sin(self.pitch))
        lateral = xn * z
        return forward, lateral, valid

    def point_from_depth(self, u, v, z):
        """3D position of pixels with known camera depth z (metres along the optical axis).

        Returns (forward, lateral, height_above_ground).
        """
        xn, yn = self.cam.normalize(u, v)
        xn, yn = self._unroll(xn, yn)
        z = np.asarray(z, dtype=np.float64)
        forward = z * (math.cos(self.pitch) - yn * math.sin(self.pitch))
        height = self.h - z * (yn * math.cos(self.pitch) + math.sin(self.pitch))
        lateral = xn * z
        return forward, lateral, height

    def ground_depth(self, u, v):
        """Camera depth z the ground would have at pixels (u, v) (nan above the horizon)."""
        xn, yn = self.cam.normalize(u, v)
        xn, yn = self._unroll(xn, yn)
        denom = yn * math.cos(self.pitch) + math.sin(self.pitch)
        with np.errstate(divide="ignore", invalid="ignore"):
            return np.where(denom > math.sin(MIN_GROUND_ANGLE),
                            self.h / np.maximum(denom, 1e-9), np.nan)

    def height_at(self, u, v, forward_m: float):
        """Height above ground of the ray through (u, v) at a given forward distance."""
        xn, yn = self.cam.normalize(u, v)
        xn, yn = self._unroll(xn, yn)
        denom = math.cos(self.pitch) - yn * math.sin(self.pitch)
        with np.errstate(divide="ignore", invalid="ignore"):
            z = forward_m / np.where(np.abs(denom) > 1e-6, denom, 1e-6)
        return self.h - z * (yn * math.cos(self.pitch) + math.sin(self.pitch))

    def lateral_at(self, u, v, forward_m: float):
        xn, yn = self.cam.normalize(u, v)
        xn, yn = self._unroll(xn, yn)
        denom = math.cos(self.pitch) - yn * math.sin(self.pitch)
        with np.errstate(divide="ignore", invalid="ignore"):
            z = forward_m / np.where(np.abs(denom) > 1e-6, denom, 1e-6)
        return xn * z

    # -- ground -> image ----------------------------------------------------
    def project(self, forward, lateral, height=0.0):
        """World point(s) -> pixel(s). Returns (u, v, in_front)."""
        forward = np.asarray(forward, dtype=np.float64)
        lateral = np.asarray(lateral, dtype=np.float64)
        height = np.asarray(height, dtype=np.float64)
        p = self.pitch
        drop = self.h - height  # how far below the camera the point is
        z = forward * math.cos(p) + drop * math.sin(p)
        y = drop * math.cos(p) - forward * math.sin(p)
        in_front = z > 0.05
        zs = np.where(in_front, z, np.nan)
        xn, yn = lateral / zs, y / zs
        xn, yn = self._reroll(xn, yn)
        u, v = self.cam.project_normalized(xn, yn)
        return u, v, in_front

    def horizon_v(self, u: float = None) -> float:
        """Image row of the horizon at column u (centre if None)."""
        u = self.cam.cx if u is None else u
        xn = (u - self.cam.cx) / self.cam.fx
        yn_level = -math.tan(self.pitch)
        # undo roll on the horizon line: points with unrolled yn == -tan(p)
        c, s = math.cos(self.roll), math.sin(self.roll)
        # unrolled y = xn*s + yn*c = yn_level  ->  yn = (yn_level - xn*s)/c
        yn = (yn_level - xn * s) / c if abs(c) > 1e-6 else yn_level
        return yn * self.cam.fy + self.cam.cy

    def bev_homography(self, forward_range=(1.0, 6.0), lateral_half=2.5,
                       out_size=(200, 200)) -> Optional[np.ndarray]:
        """Homography from the camera image to a bird's-eye view of the ground.

        In the output, x = lateral (left to right) and y = forward (far at the top).
        Returns None if the ground region is not in view.
        """
        import cv2
        f0, f1 = forward_range
        corners_world = [(f1, -lateral_half), (f1, lateral_half),
                         (f0, lateral_half), (f0, -lateral_half)]
        u, v, ok = self.project([c[0] for c in corners_world], [c[1] for c in corners_world])
        if not np.all(ok) or np.any(~np.isfinite(u)) or np.any(~np.isfinite(v)):
            return None
        w, h = out_size
        src = np.float32(np.stack([u, v], axis=-1))
        dst = np.float32([[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]])
        return cv2.getPerspectiveTransform(src, dst)


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi
