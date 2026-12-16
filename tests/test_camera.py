"""Camera Module 3 Wide on its side: reading, turning upright, and the depth
model's input."""
import numpy as np
import pytest

from soundvision.capture import capture_size, upright
from soundvision.config import CameraConfig, DepthConfig, laptop_overrides, load_config
from soundvision.depth import HailoDepthModel, crop_padding
from soundvision.detector import letterbox


def _marked_sensor_picture():
    raw = np.zeros((360, 640, 3), np.uint8)
    raw[0, :, 2] = 255          # the sensor picture's top row, in red
    return raw


def test_portrait_camera_is_read_landscape_and_turned_upright():
    cfg = CameraConfig()
    assert (cfg.width, cfg.height, cfg.rotate_deg) == (360, 640, 90)
    assert capture_size(cfg) == (640, 360)
    out = upright(_marked_sensor_picture(), cfg)
    assert out.shape == (640, 360, 3)
    # a clockwise turn puts the sensor's top row down the right-hand side
    assert out[:, -1, 2].min() == 255 and out[:, 0, 2].max() == 0


def test_turning_the_other_way_and_landscape():
    out = upright(_marked_sensor_picture(), CameraConfig(rotate_deg=270))
    assert out[:, 0, 2].min() == 255 and out[:, -1, 2].max() == 0
    flat = CameraConfig(width=640, height=360, rotate_deg=0)
    assert capture_size(flat) == (640, 360)
    assert upright(_marked_sensor_picture(), flat)[0, :, 2].min() == 255


def test_a_rotation_that_is_not_a_quarter_turn_is_refused():
    with pytest.raises(ValueError):
        upright(_marked_sensor_picture(), CameraConfig(rotate_deg=45))


def test_laptop_webcam_is_upright_and_landscape():
    cfg = load_config(None, laptop_overrides())
    assert cfg.camera.rotate_deg == 0
    assert capture_size(cfg.camera) == (cfg.camera.width, cfg.camera.height) == (640, 480)


def test_depth_map_covers_the_portrait_frame_and_not_the_padding():
    frame_hw, input_hw = (640, 360), (256, 320)
    _, scale, pad = letterbox(np.zeros((*frame_hw, 3), np.uint8), input_hw)
    rel = np.full(input_hw, -1.0)
    nh, nw = round(frame_hw[0] * scale), round(frame_hw[1] * scale)
    rel[pad[1]:pad[1] + nh, pad[0]:pad[0] + nw] = 5.0
    for out_map in (rel, rel[::2, ::2]):          # output at full and half the input size
        out = crop_padding(out_map, frame_hw, input_hw, scale, pad)
        assert out.min() == 5.0
        assert abs(out.shape[1] / out.shape[0] - frame_hw[1] / frame_hw[0]) < 0.03


def test_depth_model_is_given_an_unstretched_picture():
    class FakeModel:
        input_shape = (256, 320, 3)
        output_names = ["depth"]

        def infer(self, img):
            self.seen = img
            return {"depth": img[..., 0].astype(np.float32)}

    dm = HailoDepthModel.__new__(HailoDepthModel)
    dm.cfg, dm.model, dm.out_name = DepthConfig(), FakeModel(), "depth"
    dm.cfg.postprocess = "none"
    frame = np.full((640, 360, 3), 200, np.uint8)
    rel = dm.relative_depth(frame)
    assert rel.min() == 200                       # no grey padding left in the map
    assert dm.model.seen.shape == (256, 320, 3)
    assert abs(rel.shape[1] / rel.shape[0] - 360 / 640) < 0.03
