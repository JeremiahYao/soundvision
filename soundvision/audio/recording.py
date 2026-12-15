"""Offline audio for the simulator demo: the same tones, speech, priorities and
beeps as the device, rendered into a buffer instead of a sound card."""
from __future__ import annotations

from typing import List, Optional

import numpy as np

from ..config import AudioConfig
from ..types import Alert, Priority
from .system import RecordingAudio, _Mixer
from .tones import make_tones, pan_stereo
from .tts import SpeechCache


class OfflineAudio(RecordingAudio):
    def __init__(self, cfg: AudioConfig, sample_rate: int = 48000,
                 speech: Optional[SpeechCache] = None):
        super().__init__(echo=False)
        self.cfg = cfg
        self.sr = sample_rate
        self.tones = make_tones(sample_rate)
        self.speech = speech or SpeechCache(sample_rate, cfg.voice_path, cfg.espeak_fallback,
                                            cfg.cache_dir)
        self.reset()

    def reset(self) -> None:
        self.events = []
        self.beep = None
        self.mixer = _Mixer(self.sr, self.tones["beep"], self.cfg.volume)

    def play(self, alert: Alert) -> None:
        super().play(alert)
        parts: List[np.ndarray] = []
        gap = np.zeros(int(self.sr * self.cfg.fragment_gap_s), np.float32)
        if alert.tone:
            parts += [self.tones[alert.tone], np.zeros(int(self.sr * 0.06), np.float32)]
        for f in alert.fragments:
            clip = self.speech.get(f)
            if clip is not None:
                parts += [clip, gap]
        if parts:
            stereo = pan_stereo(np.concatenate(parts), alert.pan * 0.6)
            self.mixer.submit(alert.priority, alert.key, stereo, self._now, alert.interrupt, alert.text)

    def tone(self, name: str, pan: float = 0.0, priority: Priority = Priority.SYSTEM) -> None:
        super().tone(name, pan, priority)
        self.mixer.submit(priority, f"tone:{name}", pan_stereo(self.tones[name], pan), self._now, False)

    def set_beep(self, interval: Optional[float], pan: float = 0.0) -> None:
        super().set_beep(interval, pan)
        self.mixer.set_beep(interval, pan)

    def render(self, now: Optional[float], fps: float) -> np.ndarray:
        """Audio for one video frame, in 10 ms blocks like the sound card."""
        n = int(round(self.sr / fps))
        t = self._now if now is None else now
        blocks, done, block = [], 0, int(self.sr * 0.01)
        while done < n:
            k = min(block, n - done)
            blocks.append(self.mixer.render(k, t))
            done += k
        return np.concatenate(blocks)
