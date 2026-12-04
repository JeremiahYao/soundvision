"""Text to speech with a phrase cache.

Phrases are spoken as short fragments ("person", "ahead left", "near") that
are synthesised once and kept in memory and on disk, so common alerts play
instantly instead of waiting for speech synthesis (design document:
"pre-recorded clips for common phrases").

Backends, tried in order: Piper (piper-tts), espeak-ng, none (text only).
"""
from __future__ import annotations

import hashlib
import io
import logging
import shutil
import subprocess
import threading
import wave
from pathlib import Path
from typing import Dict, Iterable, Optional

import numpy as np

log = logging.getLogger(__name__)


def resample(x: np.ndarray, sr_in: int, sr_out: int) -> np.ndarray:
    if sr_in == sr_out or x.size == 0:
        return x.astype(np.float32)
    n_out = int(round(x.size * sr_out / sr_in))
    t_in = np.arange(x.size) / sr_in
    t_out = np.arange(n_out) / sr_out
    return np.interp(t_out, t_in, x).astype(np.float32)


def wav_bytes_to_float(data: bytes):
    with wave.open(io.BytesIO(data), "rb") as wf:
        sr = wf.getframerate()
        ch = wf.getnchannels()
        width = wf.getsampwidth()
        raw = wf.readframes(wf.getnframes())
    if width != 2:
        raise ValueError("expected 16-bit audio")
    x = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
    if ch > 1:
        x = x.reshape(-1, ch).mean(axis=1)
    return x, sr


def trim_silence(x: np.ndarray, sr: int, level: float = 0.01, keep_s: float = 0.02) -> np.ndarray:
    idx = np.where(np.abs(x) > level)[0]
    if idx.size == 0:
        return x
    k = int(keep_s * sr)
    return x[max(0, idx[0] - k): min(x.size, idx[-1] + k)]


class PiperBackend:
    name = "piper"

    def __init__(self, voice_path: str):
        from piper import PiperVoice  # pip install piper-tts

        if not voice_path or not Path(voice_path).is_file():
            raise FileNotFoundError(f"Piper voice not found: {voice_path}")
        self.voice = PiperVoice.load(voice_path)

    def synth(self, text: str):
        buf = io.BytesIO()
        with wave.open(buf, "wb") as wf:
            if hasattr(self.voice, "synthesize_wav"):      # piper-tts >= 1.3
                self.voice.synthesize_wav(text, wf)
            else:                                          # piper-tts 1.2
                self.voice.synthesize(text, wf)
        return wav_bytes_to_float(buf.getvalue())


class EspeakBackend:
    name = "espeak-ng"

    def __init__(self):
        self.exe = shutil.which("espeak-ng") or shutil.which("espeak")
        if not self.exe:
            raise FileNotFoundError("espeak-ng not installed")

    def synth(self, text: str):
        out = subprocess.run([self.exe, "--stdout", "-s", "170", text],
                             capture_output=True, timeout=10).stdout
        return wav_bytes_to_float(out)


class SpeechCache:
    def __init__(self, sample_rate: int, voice_path: str = "", espeak_fallback: bool = True,
                 cache_dir: str = "cache/speech"):
        self.sr = sample_rate
        self.backend = None
        try:
            self.backend = PiperBackend(voice_path)
        except Exception as exc:
            log.warning("Piper unavailable (%s)", exc)
            if espeak_fallback:
                try:
                    self.backend = EspeakBackend()
                except Exception as exc2:
                    log.warning("espeak-ng unavailable (%s); speech will be text only", exc2)
        self.voice_id = f"{getattr(self.backend, 'name', 'none')}:{Path(voice_path).name}"
        self.cache_dir = Path(cache_dir)
        self._mem: Dict[str, np.ndarray] = {}
        self._lock = threading.Lock()
        self._synth_lock = threading.Lock()

    @property
    def available(self) -> bool:
        return self.backend is not None

    def _key(self, text: str) -> str:
        return hashlib.sha1(f"{self.voice_id}|{self.sr}|{text}".encode()).hexdigest()[:16]

    def cached(self, text: str) -> Optional[np.ndarray]:
        with self._lock:
            return self._mem.get(text)

    def get(self, text: str) -> Optional[np.ndarray]:
        """Mono float32 at the output rate, or None if speech is unavailable."""
        text = text.strip().lower()
        if not text or self.backend is None:
            return None
        hit = self.cached(text)
        if hit is not None:
            return hit
        path = self.cache_dir / f"{self._key(text)}.npy"
        if path.exists():
            try:
                clip = np.load(path)
                with self._lock:
                    self._mem[text] = clip
                return clip
            except Exception:
                pass
        with self._synth_lock:
            try:
                x, sr = self.backend.synth(text)
            except Exception as exc:
                log.warning("speech synthesis failed for %r: %s", text, exc)
                return None
        clip = resample(trim_silence(x, sr), sr, self.sr)
        with self._lock:
            self._mem[text] = clip
        try:
            self.cache_dir.mkdir(parents=True, exist_ok=True)
            np.save(path, clip)
        except Exception:
            pass
        return clip

    def prewarm(self, phrases: Iterable[str]) -> threading.Thread:
        phrases = list(phrases)

        def run():
            for p in phrases:
                self.get(p)
            log.info("speech cache ready (%d phrases)", len(phrases))

        th = threading.Thread(target=run, name="speech-prewarm", daemon=True)
        th.start()
        return th


def common_phrases() -> list:
    from ..types import SPOKEN_LABELS

    words = set(SPOKEN_LABELS.values()) | {"obstacle", "something"}
    words |= {"stop", "at head height", "ahead", "ahead left", "ahead right", "behind you",
              "very close", "near", "far", "space on left", "space on right", "path clear",
              "approaching", "from behind", "traffic light", "appears red", "appears green",
              "appears amber", "unclear", "zebra crossing", "steps", "view blocked",
              "view unclear", "clean the lens", "low light", "system slow", "device hot",
              "reduced performance", "power low", "adjust device", "camera not working",
              "battery", "battery estimate", "quiet mode on", "quiet mode off",
              "nothing recognised ahead", "shutting down", "soundvision ready",
              "soundvision restarted", "object detection not available",
              "system error", "restarting"}
    words |= {f"{p} percent" for p in range(0, 101, 5)}
    return sorted(words)
