"""tools/exit_check_photo.py: the exit check on a photo file."""
import math
import sys
from pathlib import Path

import cv2

from soundvision.config import load_config
from soundvision.geometry import CameraModel
from soundvision.sim import Scenario, SimObject, SimWorld
from soundvision.types import Pose

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import exit_check_photo  # noqa: E402

PITCH = math.radians(16.0)


def _photo(tmp_path, objects, name):
    cfg = load_config(None)
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    w = SimWorld(Scenario("t", "", 1.0, user_speed=0.0, objects=objects), cfg, cam)
    path = tmp_path / f"{name}.png"
    cv2.imwrite(str(path), w.render(Pose(PITCH, 0.0, True)))
    return str(path), cfg


def _check(path, cfg, r, tmp_path):
    out = tmp_path / "marked.jpg"
    v, img = exit_check_photo.check_photo(path, r, cfg.mount.camera_height_m, 16.0,
                                          cfg.camera.diag_fov_deg, cfg, str(out))
    assert out.exists() and img.shape[0] == 640
    return v


def test_photo_of_a_post_beside_the_path_drops_the_stop(tmp_path):
    path, cfg = _photo(tmp_path, [SimObject(None, 0.78, 0.5, width=0.15, height=2.5,
                                            colour=(140, 140, 135))], "post")
    assert _check(path, cfg, math.hypot(0.78, 0.425), tmp_path).side


def test_photo_of_an_awning_keeps_the_stop(tmp_path):
    path, cfg = _photo(tmp_path, [SimObject(None, 1.2, 0.0, width=1.2, height=0.4, bottom=1.62)], "awning")
    h = cfg.mount.camera_height_m - cfg.ultrasonic.below_camera_m
    v = _check(path, cfg, math.hypot(1.2, 1.62 - h), tmp_path)
    assert not v.side


def test_the_tool_runs_from_the_command_line(tmp_path, capsys):
    path, cfg = _photo(tmp_path, [SimObject(None, 1.2, 0.0, width=1.2, height=0.4, bottom=1.62)], "a")
    big = cv2.resize(cv2.imread(path), (1080, 1920))          # a phone-sized photo
    cv2.imwrite(path, big)
    assert exit_check_photo.main([path, "--range", "1.24", "--fov", str(cfg.camera.diag_fov_deg)]) == 0
    out = capsys.readouterr().out
    assert "KEEP STOP" in out and (tmp_path / "a_exitcheck.jpg").exists()
