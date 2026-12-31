"""Audio output: one speech/tone channel with priorities, plus warning beeps.

* A higher-priority alert interrupts whatever is playing (urgent > warning >
  system > info). A newer alert with the same key replaces an older one.
* Warning beeps repeat at the interval the alert engine asks for, panned to
  the obstacle's side, and pause while speech is playing so words stay clear.
* Information older than a few seconds is dropped instead of played late.
"""
from __future__ import annotations

import logging
import queue
import threading
import time
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np

from ..config import AudioConfig
from ..types import Alert, Priority
from .tones import make_tones, pan_stereo
from .tts import SpeechCache, common_phrases

log = logging.getLogger(__name__)

STALE_S = {Priority.URGENT: 1.0, Priority.WARNING: 2.0, Priority.SYSTEM: 10.0, Priority.INFO: 4.0}
RECHECK_S = 5.0          # how often to look for a sound card that isn't there


def alsa_card_names(path: str = "/proc/asound/cards") -> Optional[List[str]]:
    """The sound cards Linux knows about, read without touching PortAudio
    (None when not on Linux). Cheap enough to read every few seconds."""
    try:
        with open(path) as f:
            return [line.strip() for line in f if line.strip()]
    except OSError:
        return None


@dataclass(order=True)
class _Item:
    priority: int
    seq: int
    key: str = field(compare=False)
    audio: np.ndarray = field(compare=False)
    created: float = field(compare=False)
    text: str = field(compare=False, default="")


class _Mixer:
    """Shared state between the composer thread and the sound-card callback."""

    def __init__(self, sr: int, beep: np.ndarray, volume: float):
        self.sr = sr
        self.beep = beep
        self.volume = volume
        self.lock = threading.Lock()
        self.queue: List[_Item] = []
        self.current: Optional[_Item] = None
        self.pos = 0
        self.beep_interval: Optional[float] = None
        self.beep_pan = 0.0
        self.beep_due = 0
        self.beep_pos = -1
        self.samples = 0
        self.seq = 0

    def submit(self, priority: int, key: str, stereo: np.ndarray, created: float,
               interrupt: bool, text: str = "") -> None:
        with self.lock:
            self.seq += 1
            item = _Item(int(priority), self.seq, key, stereo, created, text)
            self.queue = [q for q in self.queue if q.key != key]
            cur = self.current
            if cur is not None and (cur.key == key or (interrupt and item.priority <= cur.priority)):
                self.current = None
                self.pos = 0
            self.queue.append(item)
            self.queue.sort()

    def set_beep(self, interval: Optional[float], pan: float) -> None:
        with self.lock:
            if interval is None:
                self.beep_interval = None
                return
            if self.beep_interval is None:
                self.beep_due = self.samples
            self.beep_interval = interval
            self.beep_pan = pan

    def busy(self) -> bool:
        with self.lock:
            return self.current is not None or bool(self.queue)

    def render(self, frames: int, now: float) -> np.ndarray:
        out = np.zeros((frames, 2), dtype=np.float32)
        with self.lock:
            filled = 0
            while filled < frames:
                if self.current is None:
                    while self.queue:
                        cand = self.queue.pop(0)
                        if now - cand.created <= STALE_S.get(Priority(cand.priority), 4.0):
                            self.current, self.pos = cand, 0
                            break
                    if self.current is None:
                        break
                cur = self.current
                n = min(frames - filled, len(cur.audio) - self.pos)
                out[filled:filled + n] = cur.audio[self.pos:self.pos + n]
                self.pos += n
                filled += n
                if self.pos >= len(cur.audio):
                    self.current = None
            speaking = filled > 0 or self.current is not None
            # warning beeps (skipped while speech/tones are playing)
            if self.beep_interval is not None and not speaking:
                start = self.samples
                i = 0 if self.beep_pos >= 0 else self.beep_due - start
                if self.beep_pos < 0 and 0 <= i < frames or (self.beep_pos < 0 and i < 0):
                    i = max(0, i)
                    self.beep_pos = 0
                    self.beep_due = start + i + int(self.beep_interval * self.sr)
                if self.beep_pos >= 0 and i < frames:
                    n = min(frames - i, len(self.beep) - self.beep_pos)
                    out[i:i + n] += pan_stereo(self.beep[self.beep_pos:self.beep_pos + n], self.beep_pan)
                    self.beep_pos += n
                    if self.beep_pos >= len(self.beep):
                        self.beep_pos = -1
            elif speaking and self.beep_interval is not None:
                self.beep_pos = -1
                self.beep_due = max(self.beep_due, self.samples + frames)
            self.samples += frames
        out *= self.volume
        np.clip(out, -1.0, 1.0, out=out)
        return out


class AudioSystem:
    """Turns Alerts into sound. Speech is composed off the main loop."""

    def __init__(self, cfg: AudioConfig, speech: Optional[SpeechCache] = None,
                 clock=time.monotonic, sd=None, card_names=alsa_card_names,
                 recheck_s: float = RECHECK_S):
        self.cfg = cfg
        self._sd = sd                       # the sounddevice module (a fake in tests)
        self._card_names = card_names
        self.recheck_s = recheck_s
        self.device_name: Optional[str] = None      # the output in use, None = none
        self._on_named = False                      # playing on the card audio.device names
        self._stream_lock = threading.Lock()
        self._stopped = threading.Event()
        self._watcher: Optional[threading.Thread] = None
        self.sr = cfg.sample_rate
        self.clock = clock
        self.tones = make_tones(self.sr)
        self.speech = speech or SpeechCache(self.sr, cfg.voice_path, cfg.espeak_fallback,
                                            cfg.cache_dir, cfg.unload_voice_idle_s)
        self.mixer = _Mixer(self.sr, self.tones["beep"], cfg.volume)
        self._jobs: "queue.Queue[Optional[Alert]]" = queue.Queue()
        self._stream = None
        self._worker = threading.Thread(target=self._compose_loop, name="audio-compose", daemon=True)
        self._print_always = cfg.backend == "print" or not self.speech.available
        self.print_text = self._print_always

    def start(self) -> "AudioSystem":
        self.speech.prewarm(common_phrases())
        self._worker.start()
        if self.cfg.backend == "sounddevice":
            try:
                self._open_stream()
            except Exception as exc:
                log.error("no audio output (%s); alerts will be printed", exc)
                self.print_text = True
            if self.cfg.device and not self._on_named:
                log.warning("sound card %r not found: looking for it every %.0f s; "
                            "plug it in and it is used at once", self.cfg.device, self.recheck_s)
                self._watcher = threading.Thread(target=self._watch, name="audio-watch", daemon=True)
                self._watcher.start()
        return self

    def _sounddevice(self):
        if self._sd is None:
            import sounddevice  # pip install sounddevice (needs libportaudio2)
            self._sd = sounddevice
        return self._sd

    def _find_named(self, sd) -> Optional[int]:
        for i, d in enumerate(sd.query_devices()):
            if self.cfg.device.lower() in d["name"].lower() and d["max_output_channels"] >= 2:
                return i
        return None

    def _open_stream(self, named_only: bool = False) -> None:
        """Open the card audio.device names, else (unless named_only) the default."""
        sd = self._sounddevice()
        device = self._find_named(sd) if self.cfg.device else None
        if device is None and named_only:
            return

        def callback(outdata, frames, time_info, status):
            outdata[:] = self.mixer.render(frames, self.clock())

        stream = sd.OutputStream(samplerate=self.sr, channels=2, dtype="float32",
                                 blocksize=int(self.sr * 0.01), latency="low",
                                 device=device, callback=callback)
        stream.start()
        with self._stream_lock:
            self._stream = stream
        self._on_named = device is not None and bool(self.cfg.device)
        self.device_name = (sd.query_devices(device, "output")["name"]
                            if device is not None else "default device")
        log.info("audio output: %s", self.device_name)

    def _card_listed(self) -> bool:
        """Is a card with audio.device in its name plugged in? Read from Linux's
        card list, so PortAudio is only restarted once there is one. Off Linux,
        only look while there is no output at all."""
        names = self._card_names() if self._card_names else None
        if names is None:
            return self._stream is None
        want = self.cfg.device.lower()
        return any(want in n.lower() for n in names)

    def _watch(self) -> None:
        """Until the named card is in use: look for it every recheck_s, and
        switch to it as soon as it is there. PortAudio reads the device list
        only when it starts, so it is restarted to see a new card."""
        while not self._stopped.wait(self.recheck_s):
            if self._on_named:
                return
            if not self._card_listed():
                continue
            sd = self._sounddevice()
            try:
                with self._stream_lock:
                    old, self._stream = self._stream, None
                if old is not None:
                    old.stop()
                    old.close()
                getattr(sd, "_terminate", lambda: None)()
                getattr(sd, "_initialize", lambda: None)()
                self._open_stream(named_only=True)
            except Exception as exc:
                log.debug("sound card not usable yet (%s)", exc)
            if not self._on_named:
                if self._stream is None:
                    try:
                        self._open_stream()      # not usable yet: back to the default
                    except Exception:
                        pass
                continue
            if self._on_named:
                log.info("sound card found: %s", self.device_name)
                self.print_text = self._print_always
                self.play(Alert(Priority.SYSTEM, "audio_ready", ["audio ready"], tone="system",
                                created=self.clock()))
                return

    # -- public API -------------------------------------------------------------
    def play(self, alert: Alert) -> None:
        # Fast path: urgent alerts whose words are already cached play right now.
        if alert.priority == Priority.URGENT:
            clips = [self.speech.cached(f.strip().lower()) for f in alert.fragments]
            if all(c is not None for c in clips):
                self._submit(alert, clips)
                return
        self._jobs.put(alert)

    def tone(self, name: str, pan: float = 0.0, priority: Priority = Priority.SYSTEM) -> None:
        clip = self.tones[name]
        self.mixer.submit(priority, f"tone:{name}", pan_stereo(clip, pan), self.clock(), False)

    def save_memory(self, level: int) -> None:
        from .tts import essential_phrases
        self.speech.save_memory(level, essential_phrases())

    def set_beep(self, interval: Optional[float], pan: float = 0.0) -> None:
        self.mixer.set_beep(interval, pan)

    def busy(self) -> bool:
        return self.mixer.busy() or not self._jobs.empty()

    def wait_idle(self, timeout: float = 5.0) -> None:
        end = time.monotonic() + timeout
        while self.busy() and time.monotonic() < end:
            time.sleep(0.05)

    def stop(self) -> None:
        self._stopped.set()
        self._jobs.put(None)
        with self._stream_lock:
            stream, self._stream = self._stream, None
        if stream is not None:
            try:
                stream.stop()
                stream.close()
            except Exception:
                pass

    # -- internals ----------------------------------------------------------------
    def _compose_loop(self) -> None:
        while True:
            alert = self._jobs.get()
            if alert is None:
                return
            # One failure must not end this thread: every later alert whose
            # words are not cached would then never be heard, with no sign.
            try:
                self._submit(alert, [self._clip(f) for f in alert.fragments])
            except Exception:
                log.exception("could not play alert %r", alert.text)

    def _clip(self, fragment: str) -> Optional[np.ndarray]:
        """The fragment's speech, or None (the rest of the alert still plays)."""
        try:
            return self.speech.get(fragment)
        except Exception:
            log.exception("speech failed for %r", fragment)
            return None

    def _submit(self, alert: Alert, clips: List[Optional[np.ndarray]]) -> None:
        if self.print_text:
            print(f"[{alert.priority.name}] {alert.text}", flush=True)
        parts: List[np.ndarray] = []
        gap = np.zeros(int(self.sr * self.cfg.fragment_gap_s), dtype=np.float32)
        if alert.tone:
            parts += [self.tones[alert.tone], np.zeros(int(self.sr * 0.06), dtype=np.float32)]
        for c in clips:
            if c is not None:
                parts += [c, gap]
        if not parts:
            return
        mono = np.concatenate(parts)
        # speech is panned part of the way so it stays easy to understand
        stereo = pan_stereo(mono, alert.pan * 0.6)
        self.mixer.submit(alert.priority, alert.key, stereo, alert.created or self.clock(),
                          alert.interrupt, alert.text)


class RecordingAudio:
    """Stand-in used by the simulator and tests: records what would be heard."""

    def __init__(self, echo: bool = False):
        self.events: List[tuple] = []  # (time, kind, detail)
        self.echo = echo
        self.beep: Optional[tuple] = None
        self._now = 0.0
        self.memory_level = 0

    def set_time(self, now: float) -> None:
        self._now = now

    def start(self) -> "RecordingAudio":
        return self

    def play(self, alert: Alert) -> None:
        self.events.append((self._now, alert.priority.name, alert.text))
        if self.echo:
            print(f"{self._now:6.2f}s  [{alert.priority.name:7}] {alert.text}")

    def tone(self, name: str, pan: float = 0.0, priority: Priority = Priority.SYSTEM) -> None:
        self.events.append((self._now, "TONE", name))

    def save_memory(self, level: int) -> None:
        self.memory_level = level

    def set_beep(self, interval: Optional[float], pan: float = 0.0) -> None:
        state = None if interval is None else (round(interval, 2), round(pan, 2))
        if (state is None) != (self.beep is None):
            self.events.append((self._now, "BEEP", "on" if state else "off"))
            if self.echo:
                print(f"{self._now:6.2f}s  [BEEP   ] {'on' if state else 'off'}")
        self.beep = state

    def busy(self) -> bool:
        return False

    def wait_idle(self, timeout: float = 0.0) -> None:
        pass

    def stop(self) -> None:
        pass

    def texts(self, kind: Optional[str] = None) -> List[str]:
        return [e[2] for e in self.events if kind is None or e[1] == kind]


def make_audio(cfg: AudioConfig):
    return AudioSystem(cfg)
