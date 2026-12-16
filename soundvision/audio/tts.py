"""Text to speech with a phrase cache.

Phrases are spoken as short fragments ("person", "ahead left", "near") that
are synthesised once and kept in memory and on disk, so common alerts play
instantly instead of waiting for speech synthesis (design document:
"pre-recorded clips for common phrases").

Backends, tried in order: Piper (piper-tts), espeak-ng, none (text only).
"""
from __future__ import annotations

import gc
import hashlib
import io
import logging
import shutil
import subprocess
import threading
import time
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


def _piper_voice_class():
    """PiperVoice from piper-tts; the module was renamed from piper to piper_tts."""
    try:
        from piper_tts import PiperVoice  # type: ignore
    except ImportError:
        from piper import PiperVoice  # type: ignore  # pip install piper-tts
    return PiperVoice


class PiperBackend:
    name = "piper"

    def __init__(self, voice_path: str):
        PiperVoice = _piper_voice_class()

        if not voice_path or not Path(voice_path).is_file():
            raise FileNotFoundError(f"Piper voice not found: {voice_path}")
        self.voice_path = voice_path
        self.voice = PiperVoice.load(voice_path)

    def unload(self) -> None:
        """Free the voice's memory; the next synth() loads it again."""
        if self.voice is not None:
            self.voice = None
            gc.collect()
            log.info("voice unloaded to free memory")

    def synth(self, text: str):
        if self.voice is None:
            t0 = time.monotonic()
            self.voice = _piper_voice_class().load(self.voice_path)
            log.info("voice reloaded in %.1f s for %r", time.monotonic() - t0, text)
        buf = io.BytesIO()
        with wave.open(buf, "wb") as wf:
            if hasattr(self.voice, "synthesize_wav"):      # piper-tts >= 1.3
                self.voice.synthesize_wav(text, wf)
            else:                                          # piper-tts 1.2
                self.voice.synthesize(text, wf)
        return wav_bytes_to_float(buf.getvalue())


class WindowsSapiBackend:
    """Windows' built-in voices through PowerShell (no install needed)."""
    name = "windows"

    def __init__(self):
        import platform
        if platform.system() != "Windows":
            raise OSError("not Windows")
        self.exe = shutil.which("powershell") or shutil.which("pwsh")
        if not self.exe:
            raise FileNotFoundError("PowerShell not found")

    def _run(self, pairs):
        lines = ["Add-Type -AssemblyName System.Speech",
                 "$s = New-Object System.Speech.Synthesis.SpeechSynthesizer"]
        for text, path in pairs:
            t = text.replace("'", "''")
            lines += [f"$s.SetOutputToWaveFile('{path}')", f"$s.Speak('{t}')"]
        lines.append("$s.Dispose()")
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        subprocess.run([self.exe, "-NoProfile", "-Command", "; ".join(lines)],
                       capture_output=True, timeout=30 + 3 * len(pairs), creationflags=flags)

    def synth(self, text: str):
        return self.synth_many([text])[0]

    def synth_many(self, texts):
        import tempfile
        tmp = Path(tempfile.mkdtemp())
        pairs = [(t, str(tmp / f"{i}.wav")) for i, t in enumerate(texts)]
        self._run(pairs)
        out = []
        for _, path in pairs:
            try:
                out.append(wav_bytes_to_float(Path(path).read_bytes()))
            except Exception:
                out.append((np.zeros(0, np.float32), 22050))
        shutil.rmtree(tmp, ignore_errors=True)
        return out


class MacSayBackend:
    """macOS's built-in `say` command."""
    name = "macos"

    def __init__(self):
        import platform
        if platform.system() != "Darwin" or not shutil.which("say"):
            raise OSError("not macOS")

    def synth(self, text: str):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "s.wav"
            subprocess.run(["say", "-o", str(path), "--data-format=LEI16@22050", text],
                           capture_output=True, timeout=20)
            return wav_bytes_to_float(path.read_bytes())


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
                 cache_dir: str = "cache/speech", unload_idle_s: float = 0.0):
        self.sr = sample_rate
        # Unload the voice this long after it was last used (0 = keep it loaded).
        # Phrases already made are kept as audio, so only new phrases need it.
        self.unload_idle_s = unload_idle_s
        self._last_synth = 0.0
        self._unload_timer: Optional[threading.Timer] = None
        self.backend = None
        try:
            self.backend = PiperBackend(voice_path)
        except Exception as exc:
            log.info("Piper unavailable (%s)", exc)
            fallbacks = [WindowsSapiBackend, MacSayBackend] + ([EspeakBackend] if espeak_fallback else [])
            for cls in fallbacks:
                try:
                    self.backend = cls()
                    break
                except Exception:
                    continue
            if self.backend is None:
                log.warning("no speech engine found; speech will be text only")
        self.voice_id = f"{getattr(self.backend, 'name', 'none')}:{Path(voice_path).name}"
        self.cache_dir = Path(cache_dir)
        self._mem: Dict[str, np.ndarray] = {}
        self._lock = threading.Lock()
        self._synth_lock = threading.Lock()
        # Set when memory runs short: the voice is not loaded again.
        self.voice_locked = False
        self._fallback = None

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
        backend = self.backend
        if self.voice_locked and hasattr(backend, "unload"):
            # Memory is short: don't load the big voice again. espeak-ng (a small
            # separate program) says new phrases instead; without it they are
            # skipped, but every warning phrase is already saved.
            backend = self._small_backend()
            if backend is None:
                return None
        with self._synth_lock:
            try:
                x, sr = backend.synth(text)
            except Exception as exc:
                log.warning("speech synthesis failed for %r: %s", text, exc)
                return None
            finally:
                self._last_synth = time.monotonic()
        self._schedule_unload()
        return self._store(text, x, sr)

    def _small_backend(self):
        if self._fallback is None:
            try:
                self._fallback = EspeakBackend()
            except Exception:
                self._fallback = False
        return self._fallback or None

    def save_memory(self, level: int, keep: Iterable[str] = ()) -> None:
        """Level 1+: unload the voice now and keep it unloaded. Level 3: keep only
        the `keep` phrases in memory (the rest are reloaded from disk if needed)."""
        if level >= 1 and not self.voice_locked:
            self.voice_locked = True
            if self._unload_timer is not None:
                self._unload_timer.cancel()
            if hasattr(self.backend, "unload"):
                with self._synth_lock:
                    self.backend.unload()
        if level >= 3:
            keep = {k.strip().lower() for k in keep}
            with self._lock:
                self._mem = {k: v for k, v in self._mem.items() if k in keep}
            gc.collect()

    def _schedule_unload(self) -> None:
        if self.unload_idle_s <= 0 or not hasattr(self.backend, "unload"):
            return
        if self._unload_timer is not None:
            self._unload_timer.cancel()
        self._unload_timer = threading.Timer(self.unload_idle_s, self._unload_if_idle)
        self._unload_timer.daemon = True
        self._unload_timer.start()

    def _unload_if_idle(self) -> None:
        with self._synth_lock:
            if time.monotonic() - self._last_synth >= self.unload_idle_s * 0.99:
                self.backend.unload()

    def _store(self, text: str, x: np.ndarray, sr: int) -> Optional[np.ndarray]:
        if x.size == 0:
            return None
        clip = resample(trim_silence(x, sr), sr, self.sr)
        with self._lock:
            self._mem[text] = clip
        try:
            self.cache_dir.mkdir(parents=True, exist_ok=True)
            np.save(self.cache_dir / f"{self._key(text)}.npy", clip)
        except Exception:
            pass
        return clip

    def prewarm(self, phrases: Iterable[str]) -> threading.Thread:
        phrases = list(phrases)

        def run():
            many = getattr(self.backend, "synth_many", None)
            if many is not None:
                # one call for all missing phrases (Windows voices start slowly)
                todo = [p for p in phrases if self.cached(p) is None
                        and not (self.cache_dir / f"{self._key(p)}.npy").exists()]
                for i in range(0, len(todo), 40):
                    chunk = todo[i:i + 40]
                    try:
                        results = many(chunk)
                    except Exception as exc:
                        log.warning("speech synthesis failed: %s", exc)
                        break
                    for text, (x, sr) in zip(chunk, results):
                        self._store(text, x, sr)
            for p in phrases:
                self.get(p)
            log.info("speech cache ready (%d phrases)", len(phrases))
            self._last_synth = time.monotonic()
            self._schedule_unload()

        th = threading.Thread(target=run, name="speech-prewarm", daemon=True)
        th.start()
        return th


def essential_phrases() -> list:
    """What must still be said when memory is nearly gone."""
    from ..types import SPOKEN_LABELS

    words = set(SPOKEN_LABELS.values()) | {"obstacle", "something"}
    words |= {"stop", "at head height", "ahead", "ahead left", "ahead right", "behind you",
              "very close", "near", "far", "approaching", "from behind", "memory low",
              "obstacle warnings only", "view blocked", "camera not working", "power low",
              "system error", "restarting", "soundvision restarted", "shutting down"}
    return sorted(words)


def common_phrases() -> list:
    from ..types import SPOKEN_LABELS

    words = set(SPOKEN_LABELS.values()) | {"obstacle", "something"}
    words |= {"stop", "at head height", "ahead", "ahead left", "ahead right", "behind you",
              "very close", "near", "far", "space on left", "space on right", "path clear",
              "approaching", "from behind", "traffic light", "appears red", "appears green",
              "appears amber", "unclear", "zebra crossing", "steps", "view blocked",
              "view unclear", "clean the lens", "low light", "system slow", "device hot",
              "reduced performance", "power low", "memory low", "adjust device", "camera not working",
              "battery", "battery estimate", "quiet mode on", "quiet mode off",
              "obstacle warnings only",
              "nothing recognised ahead", "shutting down", "soundvision ready",
              "soundvision restarted", "object detection not available",
              "system error", "restarting"}
    words |= {f"{p} percent" for p in range(0, 101, 5)}
    return sorted(words)
