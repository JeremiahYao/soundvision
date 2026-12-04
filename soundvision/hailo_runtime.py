"""Thin wrapper around HailoRT for the Raspberry Pi AI HAT+ (Hailo-8L).

Both the detector and the depth model share one virtual device. The HailoRT
scheduler switches between them, so no manual activation is needed.

Install on the Pi with:  sudo apt install hailo-all   (then reboot)
Check the board with:    hailortcli fw-control identify
"""
from __future__ import annotations

import logging
import threading
from typing import Dict, List, Tuple

import numpy as np

log = logging.getLogger(__name__)

_vdevice = None
_vdevice_lock = threading.Lock()


def shared_vdevice():
    global _vdevice
    with _vdevice_lock:
        if _vdevice is None:
            from hailo_platform import HailoSchedulingAlgorithm, VDevice

            params = VDevice.create_params()
            params.scheduling_algorithm = HailoSchedulingAlgorithm.ROUND_ROBIN
            _vdevice = VDevice(params)
            log.info("Hailo device opened")
        return _vdevice


class HailoModel:
    """One compiled model (.hef) with a persistent inference pipeline."""

    def __init__(self, hef_path: str):
        from hailo_platform import (HEF, ConfigureParams, FormatType, HailoStreamInterface,
                                    InferVStreams, InputVStreamParams, OutputVStreamParams)

        self.path = hef_path
        self.hef = HEF(hef_path)
        vdevice = shared_vdevice()
        params = ConfigureParams.create_from_hef(self.hef, interface=HailoStreamInterface.PCIe)
        self.network_group = vdevice.configure(self.hef, params)[0]
        self.in_params = InputVStreamParams.make(self.network_group, format_type=FormatType.UINT8)
        self.out_params = OutputVStreamParams.make(self.network_group, format_type=FormatType.FLOAT32)
        in_info = self.hef.get_input_vstream_infos()[0]
        self.input_name = in_info.name
        self.input_shape: Tuple[int, int, int] = tuple(int(x) for x in in_info.shape)  # H, W, C
        self.output_infos = self.hef.get_output_vstream_infos()
        self.output_names: List[str] = [o.name for o in self.output_infos]
        self._lock = threading.Lock()
        self._pipeline = InferVStreams(self.network_group, self.in_params, self.out_params)
        self._pipeline.__enter__()
        log.info("loaded %s: input %s %s, outputs %s", hef_path, self.input_name,
                 self.input_shape, self.output_names)

    def infer(self, image_hwc: np.ndarray) -> Dict[str, object]:
        """Run one image (already resized to input_shape, RGB uint8)."""
        if image_hwc.shape != self.input_shape:
            raise ValueError(f"expected input {self.input_shape}, got {image_hwc.shape}")
        batch = np.ascontiguousarray(image_hwc[np.newaxis, ...], dtype=np.uint8)
        with self._lock:
            return self._pipeline.infer({self.input_name: batch})

    def close(self) -> None:
        try:
            self._pipeline.__exit__(None, None, None)
        except Exception:
            pass

    def describe(self) -> str:
        lines = [f"{self.path}", f"  input  {self.input_name}: {self.input_shape}"]
        for o in self.output_infos:
            lines.append(f"  output {o.name}: shape {tuple(o.shape)}, format {o.format.order}")
        return "\n".join(lines)


def parse_nms_by_class(output, num_classes_hint: int = 80) -> List[Tuple[int, float, Tuple[float, float, float, float]]]:
    """Decode HailoRT 'NMS by class' output (one image).

    HailoRT returns either a per-class list of (N, 5) arrays
    [y_min, x_min, y_max, x_max, score] (normalised 0..1), or, in older
    versions, one flat float array: [n0, n0*5 values, n1, n1*5 values, ...].
    Returns a list of (class_id, score, (x1, y1, x2, y2) normalised).
    """
    dets = []
    # unwrap the batch dimension
    if isinstance(output, (list, tuple)) and len(output) == 1 and isinstance(output[0], (list, tuple, np.ndarray)):
        inner = output[0]
        if isinstance(inner, (list, tuple)) or (isinstance(inner, np.ndarray) and inner.dtype == object):
            output = inner
    if isinstance(output, np.ndarray) and output.dtype != object:
        flat = output.reshape(-1).astype(np.float32)
        i, cls = 0, 0
        while i < flat.size and cls < num_classes_hint:
            n = int(round(flat[i]))
            i += 1
            if n < 0 or i + n * 5 > flat.size:
                break
            for k in range(n):
                y1, x1, y2, x2, s = flat[i + k * 5: i + k * 5 + 5]
                dets.append((cls, float(s), (float(x1), float(y1), float(x2), float(y2))))
            i += n * 5
            cls += 1
        return dets
    for cls, arr in enumerate(output):
        arr = np.asarray(arr, dtype=np.float32)
        if arr.size == 0:
            continue
        for row in arr.reshape(-1, 5):
            y1, x1, y2, x2, s = row
            dets.append((cls, float(s), (float(x1), float(y1), float(x2), float(y2))))
    return dets
