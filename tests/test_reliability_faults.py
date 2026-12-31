"""Faults outside the obstacle code must not stop the warnings.

Found in the overnight reliability review (OVERNIGHT_REPORT.md)."""
import numpy as np

from soundvision.audio import RecordingAudio
from soundvision.config import load_config
from soundvision.detector import NullDetector
from soundvision.geometry import CameraModel
from soundvision.pipeline import Pipeline
from soundvision.sensors.imu import PoseSource
from soundvision.types import Alert, Priority


class _FullDisk:
    """An alert log on an SD card with no space left."""

    def __init__(self):
        self.closed = False

    def write(self, s):
        raise OSError(28, "No space left on device")

    def flush(self):
        raise OSError(28, "No space left on device")

    def close(self):
        self.closed = True
        raise OSError(28, "No space left on device")


def _pipe(tmp_path):
    cfg = load_config(None, {"system": {"log_dir": str(tmp_path), "log_alerts": True}})
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    audio = RecordingAudio()
    pipe = Pipeline(cfg, cam, NullDetector(), audio, PoseSource(cfg.mount, None), 0.0, read_hw=False)
    assert pipe._alert_log is not None
    pipe._alert_log.close()
    return cfg, pipe, audio


def test_full_disk_alert_log_does_not_stop_the_frame(tmp_path):
    # Before the fix the OSError left step(): the main loop said "system error,
    # restarting" and exited, the alerts after the first in that frame were
    # never played, and the restarted service crashed at its first alert again.
    cfg, pipe, audio = _pipe(tmp_path)
    disk = _FullDisk()
    pipe._alert_log = disk
    stop = Alert(Priority.URGENT, "stop", ["stop"], created=1.0)
    other = Alert(Priority.SYSTEM, "camera", ["camera not working"], created=1.0)
    pipe.engine.update = lambda scene, status, events, now: ([stop, other], None)
    frame = np.full((cfg.camera.height, cfg.camera.width, 3), 120, np.uint8)
    res = pipe.step(frame, 1.0)                       # must not raise
    assert [a.key for a in res.alerts] == ["stop", "camera"]
    assert audio.texts() == ["stop", "camera not working"]    # both handed to audio
    assert pipe._alert_log is None and disk.closed            # log switched off
    pipe.step(frame, 1.1)                             # later frames go on too
    pipe.say(Alert(Priority.URGENT, "stop", ["stop"], created=1.2), 1.2)
    assert audio.texts().count("stop") == 3
    pipe.close()                                      # and so does stopping


def test_alert_log_still_written_when_the_disk_is_fine(tmp_path):
    cfg, pipe, audio = _pipe(tmp_path)
    pipe._alert_log = open(tmp_path / "alerts.log", "a", encoding="utf-8")
    pipe.say(Alert(Priority.URGENT, "stop", ["stop"], created=0.5), 0.5)
    pipe.close()
    line = (tmp_path / "alerts.log").read_text(encoding="utf-8").strip()
    assert line.endswith("0.50\tURGENT\tstop")


def test_device_starts_when_the_crash_marker_cannot_be_written(tmp_path):
    # The crash marker is written before the main loop starts. If the SD card
    # is full or the marker can't be written, start-up used to end with an
    # OSError: no warnings at all, and systemd restarting it again and again.
    from soundvision.app import run_live
    from soundvision.config import laptop_overrides
    from soundvision.fakes import write_sim_video
    video = write_sim_video(tmp_path / "v.avi", "approach_person", seconds=1.0)
    cfg = load_config(None, laptop_overrides(video))
    cfg.system.systemd_watchdog = False
    cfg.system.show_hud = False
    cfg.system.log_dir = str(tmp_path / "logs")
    (tmp_path / "logs" / "running.marker").mkdir(parents=True)   # can't be written or removed
    audio = RecordingAudio()
    code = run_live(cfg, max_seconds=0.5, fake_sensors=True, detector=NullDetector(), audio=audio)
    assert code == 0
    assert any("soundvision ready" in t for t in audio.texts())


def _walk_to_glass(stand_m, after_m=None, until=10.0):
    """Walk at 0.8 m/s toward something only the ultrasonic sensor sees (a
    glass door), stop stand_m from it; from 6 s the reading is after_m (the
    door opened) if given. Returns the (time, kind, text) heard and pressing
    "what's ahead" at 8 s."""
    from soundvision.sensors.buttons import AHEAD_PRESS
    from soundvision.sensors.ultrasonic import Ultrasonic
    cfg = load_config(None, {"system": {"log_alerts": False}})
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    clock = {"t": 0.0}
    us = Ultrasonic(cfg.ultrasonic, clock=lambda: clock["t"])
    audio = RecordingAudio()
    pipe = Pipeline(cfg, cam, NullDetector(), audio, PoseSource(cfg.mount, None), 0.0,
                    ultrasonic=us, read_hw=False)
    # a sharp, well-lit picture of nothing: the camera may vouch for the view
    frame = np.random.default_rng(0).integers(60, 200, (cfg.camera.height, cfg.camera.width, 3)
                                              ).astype(np.uint8)
    t, nxt, pressed = 0.0, 0.0, False
    while t < until:
        while nxt <= t + 1e-9:
            d = max(stand_m, 2.0 - 0.8 * nxt)
            if after_m is not None and nxt >= 6.0:
                d = after_m
            us.push(d, t=nxt)
            nxt = round(nxt + 0.1, 3)
        clock["t"] = t
        audio.set_time(t)
        if t >= 8.0 and not pressed:
            pipe.buttons.put(AHEAD_PRESS)
            pressed = True
        pipe.step(frame, t)
        t = round(t + 1 / 15, 4)
    pipe.close()
    return [e for e in audio.events if e[1] != "BEEP"]


def test_no_path_clear_when_the_echo_is_too_close_to_measure():
    # Standing 0.20 m from a glass door the camera can't see: the reading is
    # under ultrasonic.min_m (0.25 m), so it was dropped as "no reading" while
    # the sensor still counted as working, and the device said "path clear"
    # 4 s after the "stop", and "path clear" for "what's ahead".
    heard = _walk_to_glass(0.20)
    texts = [e[2] for e in heard]
    assert "stop" in texts
    assert not any("path clear" in x for x in texts), heard


def test_path_clear_still_said_once_the_echo_is_gone():
    # The same walk, but the door opens at 6 s (nothing in range): "path
    # clear" is still said, so the check above is not "never path clear".
    heard = _walk_to_glass(0.20, after_m=6.0, until=11.0)
    assert any(e[1] == "INFO" and e[2] == "path clear" and e[0] > 6.0 for e in heard), heard


def test_too_close_reading():
    from soundvision.sensors.ultrasonic import Ultrasonic
    cfg = load_config(None)
    us = Ultrasonic(cfg.ultrasonic, clock=lambda: 0.0)
    assert not us.too_close(0.0)                     # no reading yet
    us.push(0.10, t=1.0)
    assert us.too_close(1.2) and us.latest(1.2) is None
    assert not us.too_close(1.0 + cfg.ultrasonic.stale_s + 0.1)    # stale: not a reading
    us.push(0.80, t=2.0)
    assert not us.too_close(2.1)
    us.push(6.0, t=3.0)                              # beyond max_m: nothing in range
    assert not us.too_close(3.1)


class _BrokenSpeech:
    """Speech whose voice fails on one phrase; nothing is cached."""
    available = True

    def prewarm(self, phrases):
        pass

    def cached(self, text):
        return None

    def get(self, text):
        if text == "broken":
            raise RuntimeError("voice model error")
        return np.full(100, 0.1, np.float32)


def test_one_speech_failure_does_not_silence_later_alerts():
    # Before: the exception ended the audio compose thread, and every later
    # alert whose words were not cached (most warnings) was never handed to
    # the sound card, with nothing in the log after the first error.
    import time
    from soundvision.audio.system import AudioSystem
    cfg = load_config(None).audio
    cfg.backend = "print"                      # no sound card needed
    audio = AudioSystem(cfg, speech=_BrokenSpeech()).start()
    try:
        audio.play(Alert(Priority.WARNING, "a", ["broken"], tone=None, created=audio.clock()))
        audio.play(Alert(Priority.WARNING, "b", ["person", "ahead"], tone=None, created=audio.clock()))
        audio.play(Alert(Priority.WARNING, "c", ["broken", "near"], tone=None, created=audio.clock()))
        end = time.monotonic() + 3.0
        while not audio._jobs.empty() and time.monotonic() < end:
            time.sleep(0.01)
        time.sleep(0.05)
        assert audio._worker.is_alive()
        keys = [q.key for q in audio.mixer.queue]
        assert keys == ["b", "c"]              # "c" keeps the word that worked
        assert len(audio.mixer.queue[1].audio) > 0
    finally:
        audio.stop()
