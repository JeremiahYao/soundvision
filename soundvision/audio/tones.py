"""Alert tones, generated once at start-up (mono float32)."""
from __future__ import annotations

from typing import Dict, List, Tuple

import numpy as np


def _tone(freq: float, dur: float, sr: int, harmonics: float = 0.0, fade: float = 0.005,
          freq_end: float = None) -> np.ndarray:
    n = int(sr * dur)
    t = np.arange(n) / sr
    if freq_end is None:
        phase = 2 * np.pi * freq * t
    else:  # linear sweep
        k = (freq_end - freq) / dur
        phase = 2 * np.pi * (freq * t + 0.5 * k * t * t)
    wave = np.sin(phase)
    if harmonics:
        wave += harmonics * np.sin(3 * phase) / 3.0
        wave /= 1.0 + harmonics / 3.0
    nf = max(1, int(sr * fade))
    env = np.ones(n)
    env[:nf] = np.linspace(0, 1, nf)
    env[-nf:] = np.linspace(1, 0, nf)
    return (wave * env).astype(np.float32)


def _seq(parts: List[Tuple[float, float]], sr: int, harmonics: float = 0.0, amp: float = 0.8) -> np.ndarray:
    """parts = [(freq, duration)]; freq 0 = silence."""
    chunks = []
    for f, d in parts:
        if f <= 0:
            chunks.append(np.zeros(int(sr * d), dtype=np.float32))
        else:
            chunks.append(_tone(f, d, sr, harmonics))
    return (np.concatenate(chunks) * amp).astype(np.float32)


def make_tones(sr: int) -> Dict[str, np.ndarray]:
    return {
        # sharp and impossible to miss
        "urgent": _seq([(1800, 0.07), (0, 0.03), (1800, 0.07), (0, 0.03), (1800, 0.07)], sr,
                       harmonics=0.8, amp=1.0),
        # short warning beep (repeated, faster when closer)
        "beep": _seq([(950, 0.05)], sr, amp=0.6),
        # low falling "whoop" for something approaching from behind
        "rear": np.concatenate([_tone(700, 0.14, sr, freq_end=380), np.zeros(int(sr * 0.04), np.float32),
                                _tone(700, 0.14, sr, freq_end=380)]).astype(np.float32) * 0.8,
        # two falling notes: device status
        "system": _seq([(660, 0.12), (0, 0.03), (440, 0.16)], sr, amp=0.6),
        # soft single note before calm information
        "info": _seq([(520, 0.08)], sr, amp=0.4),
        # button confirmation
        "click": _seq([(1400, 0.025)], sr, amp=0.5),
        # start-up sounds
        "starting": _seq([(440, 0.15)], sr, amp=0.5),
        "ready": _seq([(523, 0.09), (659, 0.09), (784, 0.12)], sr, amp=0.6),
    }


def pan_stereo(mono: np.ndarray, pan: float) -> np.ndarray:
    """Equal-power pan: -1 = left only, +1 = right only."""
    pan = max(-1.0, min(1.0, pan))
    angle = (pan + 1.0) * np.pi / 4.0
    left, right = np.cos(angle), np.sin(angle)
    return np.stack([mono * left, mono * right], axis=1).astype(np.float32)
