"""Object detection backends. All return a list of Detection in frame pixels."""
from __future__ import annotations

import logging
from typing import List, Optional, Tuple

import numpy as np

from .config import DetectorConfig
from .timing import TIMER as T
from .types import Detection

log = logging.getLogger(__name__)


def letterbox(image: np.ndarray, size: Tuple[int, int], pad_value: int = 114):
    """Resize keeping the aspect ratio and pad to size=(H, W).

    Returns the padded image, scale and (pad_x, pad_y) to map boxes back.
    """
    import cv2

    th, tw = size
    h, w = image.shape[:2]
    scale = min(tw / w, th / h)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = cv2.resize(image, (nw, nh), interpolation=cv2.INTER_LINEAR)
    out = np.full((th, tw, 3), pad_value, dtype=np.uint8)
    px, py = (tw - nw) // 2, (th - nh) // 2
    out[py:py + nh, px:px + nw] = resized
    return out, scale, (px, py)


class Detector:
    def detect(self, frame_bgr: np.ndarray) -> List[Detection]:
        raise NotImplementedError

    def close(self) -> None:
        pass


class NullDetector(Detector):
    def detect(self, frame_bgr):
        return []


class HailoDetector(Detector):
    """YOLO detection HEF with NMS on the Hailo chip (Hailo Model Zoo style)."""

    def __init__(self, cfg: DetectorConfig):
        from .hailo_runtime import HailoModel

        self.cfg = cfg
        self.model = HailoModel(cfg.hef_path)
        if len(self.model.output_names) != 1:
            raise RuntimeError(
                f"{cfg.hef_path} has {len(self.model.output_names)} outputs; SoundVision "
                "needs a detection HEF with NMS built in (e.g. yolov8n.hef or yolov11n.hef "
                "from the Hailo Model Zoo for hailo8l). Run tools/check_hardware.py hailo.")
        self.out_name = self.model.output_names[0]

    def detect(self, frame_bgr: np.ndarray) -> List[Detection]:
        import cv2

        H, W = frame_bgr.shape[:2]
        in_h, in_w, _ = self.model.input_shape
        with T.sub("prep"):                       # timing: Python (OpenCV)
            rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
            img, scale, (px, py) = letterbox(rgb, (in_h, in_w))
        with T.sub("chip"):                       # timing: the AI chip (and the PCIe copy)
            out = self.model.infer(img)[self.out_name]
        with T.sub("post"):                       # timing: Python
            return self._boxes(out, H, W, in_h, in_w, scale, px, py)

    def _boxes(self, out, H, W, in_h, in_w, scale, px, py) -> List[Detection]:
        from .hailo_runtime import parse_nms_by_class

        dets = []
        for cls, score, (x1, y1, x2, y2) in parse_nms_by_class(out):
            if score < self.cfg.score_threshold:
                continue
            # normalised model coords -> letterboxed pixels -> frame pixels
            bx1 = (x1 * in_w - px) / scale
            by1 = (y1 * in_h - py) / scale
            bx2 = (x2 * in_w - px) / scale
            by2 = (y2 * in_h - py) / scale
            box = (float(np.clip(bx1, 0, W - 1)), float(np.clip(by1, 0, H - 1)),
                   float(np.clip(bx2, 0, W - 1)), float(np.clip(by2, 0, H - 1)))
            if box[2] - box[0] < 2 or box[3] - box[1] < 2:
                continue
            dets.append(Detection(box=box, score=score, class_id=cls))
        return dets

    def close(self) -> None:
        self.model.close()


class UltralyticsDetector(Detector):
    """CPU/GPU detection with Ultralytics YOLO, for laptops and testing."""

    def __init__(self, cfg: DetectorConfig):
        from ultralytics import YOLO  # pip install ultralytics

        self.cfg = cfg
        self.model = YOLO(cfg.ultralytics_model)

    def detect(self, frame_bgr: np.ndarray) -> List[Detection]:
        # timing: on a laptop the whole model call counts as "chip" (it runs on
        # the laptop's CPU or GPU, with its own pre- and post-processing inside)
        with T.sub("chip"):
            res = self.model(frame_bgr, verbose=False, conf=self.cfg.score_threshold, imgsz=640)[0]
        with T.sub("post"):
            return self._boxes(res)

    @staticmethod
    def _boxes(res) -> List[Detection]:
        dets = []
        boxes = res.boxes
        if boxes is None:
            return dets
        xyxy = boxes.xyxy.cpu().numpy()
        conf = boxes.conf.cpu().numpy()
        cls = boxes.cls.cpu().numpy().astype(int)
        for b, s, c in zip(xyxy, conf, cls):
            dets.append(Detection(box=tuple(float(v) for v in b), score=float(s), class_id=int(c)))
        return dets


def make_detector(cfg: DetectorConfig) -> Optional[Detector]:
    if cfg.backend == "hailo":
        return HailoDetector(cfg)
    if cfg.backend == "ultralytics":
        return UltralyticsDetector(cfg)
    if cfg.backend in ("none", "sim"):
        return NullDetector()
    raise ValueError(f"unknown detector backend {cfg.backend!r}")
