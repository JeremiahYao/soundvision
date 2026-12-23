"""Fixes from the first test on the Pi (docs/pi_test_fixes_progress.md)."""
import re
import subprocess
import sys
from pathlib import Path

import pytest

from soundvision.config import load_config

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))


# ---------------------------------------------------------------------------
# a) I2C and UART device files


def _pi(tmp_path, cmdline="console=tty1 root=PARTUUID=1 rootwait"):
    model = tmp_path / "model"
    model.write_text("Raspberry Pi 5 Model B Rev 1.0\x00")
    cmd = tmp_path / "cmdline"
    cmd.write_text(cmdline)
    return str(model), str(cmd)


def test_check_hardware_fails_with_the_fix_when_a_device_file_is_missing(tmp_path):
    import check_hardware as ch
    cfg = load_config(str(ROOT / "config.yaml"))
    model, cmd = _pi(tmp_path)
    have = {"/dev/ttyAMA0", "/dev/ttyAMA2"}                        # no /dev/i2c-1
    lines, good = ch.device_lines(cfg, exists=have.__contains__, cmdline_path=cmd, model_path=model,
                                  realpath=lambda p: p)
    assert not good
    fail = [line for line in lines if "FAIL" in line]
    assert len(fail) == 1 and "/dev/i2c-1" in fail[0] and "modprobe i2c-dev" in fail[0]
    assert "install.sh" in fail[0]
    have = {"/dev/i2c-1"}                                          # neither UART
    lines, good = ch.device_lines(cfg, exists=have.__contains__, cmdline_path=cmd, model_path=model,
                                  realpath=lambda p: p)
    fail = [line for line in lines if "FAIL" in line]
    assert not good and len(fail) == 2
    assert "/dev/ttyAMA0" in fail[0] and "dtparam=uart0=on" in fail[0]
    assert "/dev/ttyAMA2" in fail[1] and "dtoverlay=uart2-pi5" in fail[1]


def test_check_hardware_passes_when_everything_is_there(tmp_path):
    import check_hardware as ch
    cfg = load_config(str(ROOT / "config.yaml"))
    model, cmd = _pi(tmp_path, "console=serial0,115200 console=tty1 root=x")
    have = {"/dev/i2c-1", "/dev/ttyAMA0", "/dev/ttyAMA2"}
    # On the Pi 5, serial0 is the debug connector (ttyAMA10): not the sensors' pins.
    real = {"/dev/serial0": "/dev/ttyAMA10"}
    lines, good = ch.device_lines(cfg, exists=have.__contains__, cmdline_path=cmd, model_path=model,
                                  realpath=lambda p: real.get(p, p))
    assert good, lines
    assert all("FAIL" not in line for line in lines)


@pytest.mark.parametrize("cmdline", ["console=ttyAMA0,115200 root=x", "console=serial0,115200 root=x"])
def test_check_hardware_fails_on_a_serial_console_on_the_sensor_pins(tmp_path, cmdline):
    import check_hardware as ch
    cfg = load_config(str(ROOT / "config.yaml"))
    model, cmd = _pi(tmp_path, cmdline)
    have = {"/dev/i2c-1", "/dev/ttyAMA0", "/dev/ttyAMA2"}
    real = {"/dev/serial0": "/dev/ttyAMA0"}                        # dtparam=uart0_console
    lines, good = ch.device_lines(cfg, exists=have.__contains__, cmdline_path=cmd, model_path=model,
                                  realpath=lambda p: real.get(p, p))
    assert not good
    assert any("serial console" in line and "FAIL" in line for line in lines)


def test_check_hardware_skips_the_device_files_off_the_pi(tmp_path):
    import check_hardware as ch
    lines, good = ch.device_lines(load_config(None), model_path=str(tmp_path / "missing"))
    assert good and "n/a" in lines[0]


def test_install_loads_i2c_dev_at_every_boot_and_stays_safe_to_rerun():
    text = (ROOT / "deploy" / "install.sh").read_text()
    assert 'echo "i2c-dev" | sudo tee /etc/modules-load.d/i2c-dev.conf' in text   # overwritten, not appended
    assert "sudo modprobe i2c-dev" in text
    for line in ("dtparam=i2c_arm=on", "dtparam=uart0=on", "dtoverlay=uart2-pi5"):
        assert f'add_line "{line}"' in text                       # added only if missing
    assert subprocess.run(["bash", "-n", str(ROOT / "deploy" / "install.sh")]).returncode == 0


def test_install_removes_only_a_console_on_the_sensor_uarts(tmp_path):
    text = (ROOT / "deploy" / "install.sh").read_text()
    sed = re.search(r"sudo sed -i -E '([^']+)' \"\$CMDLINE\"", text).group(1)
    f = tmp_path / "cmdline.txt"
    f.write_text("console=serial0,115200 console=ttyAMA0,115200 console=tty1 root=PARTUUID=1 rootwait\n")
    for _ in range(2):                                            # twice: safe to run again
        subprocess.run(["sed", "-i", "-E", sed, str(f)], check=True)
    assert f.read_text() == "console=serial0,115200 console=tty1 root=PARTUUID=1 rootwait\n"


# ---------------------------------------------------------------------------
# b) "camera not working" only when it isn't


def _monitors(start=100.0):
    from soundvision.monitors import Monitors
    cfg = load_config(None)
    return Monitors(cfg.monitors, cfg.mount, start, read_hw=False)


def _camera_alarm(m, now, frame=None):
    st = m.update(now, frame, None)
    return any(e.key == "camera" for e in st.events)


def _frame():
    import numpy as np
    rng = np.random.default_rng(1)
    return rng.integers(60, 200, (64, 48, 3), dtype=np.uint8)


def test_slow_camera_start_gives_no_alarm():
    m = _monitors(start=100.0)
    t = 105.0                                     # models loaded, loop starts 5 s after start-up
    while t < 113.0:                              # 8 s with no frame yet
        assert not _camera_alarm(m, t), t
        t += 1.0                                  # camera.latest() waits 1 s each time
    m.frame(t)
    assert not _camera_alarm(m, t, _frame())
    assert not _camera_alarm(m, t + 0.07)


def test_camera_that_never_starts_alarms_after_the_grace_period():
    from soundvision.monitors import CAMERA_START_GRACE_S
    m = _monitors(start=100.0)
    t0 = 104.0
    assert not _camera_alarm(m, t0)
    assert not _camera_alarm(m, t0 + CAMERA_START_GRACE_S - 0.1)
    assert _camera_alarm(m, t0 + CAMERA_START_GRACE_S + 0.1)


def test_camera_that_stops_later_alarms_after_one_and_a_half_seconds():
    m = _monitors(start=100.0)
    t = 101.0
    for _ in range(30):
        m.frame(t)
        assert not _camera_alarm(m, t, _frame())
        t += 0.05
    last = t - 0.05
    assert not _camera_alarm(m, last + 1.4)
    assert _camera_alarm(m, last + 1.6)


def test_the_live_loop_says_nothing_about_the_camera_on_a_slow_start():
    """Pipeline level: an IMU-less pipeline, first frames after 3 s of None."""
    from soundvision.audio.system import RecordingAudio
    from soundvision.detector import NullDetector
    from soundvision.geometry import CameraModel
    from soundvision.pipeline import Pipeline
    from soundvision.sensors.imu import PoseSource
    cfg = load_config(None, {"system": {"log_alerts": False}})
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    audio = RecordingAudio()
    pipe = Pipeline(cfg, cam, NullDetector(), audio, PoseSource(cfg.mount, None), 0.0, read_hw=False)
    import numpy as np
    frame = np.full((cfg.camera.height, cfg.camera.width, 3), 120, np.uint8)
    t = 6.0                                       # 6 s of start-up before the loop
    for _ in range(3):
        pipe.step(None, t)
        t += 1.0
    for _ in range(20):
        pipe.step(frame, t)
        t += 0.07
    assert not any("camera" in text for text in audio.texts())


# ---------------------------------------------------------------------------
# c) "restarted" only after a crash or a watchdog restart


def test_restart_words():
    from soundvision.watchdog import restart_words
    service = {"NOTIFY_SOCKET": "/run/systemd/notify"}
    assert restart_words(True, service) == ["soundvision restarted"]       # crash / watchdog
    assert restart_words(False, service) == ["soundvision ready"]          # after a clean stop
    assert restart_words(True, {}) == ["soundvision ready"]                # started by hand
    assert restart_words(False, {}) == ["soundvision ready"]


def _live_cfg(tmp_path, video):
    from soundvision.config import laptop_overrides
    cfg = load_config(None, laptop_overrides(video))
    cfg.system.systemd_watchdog = False
    cfg.system.show_hud = False
    cfg.system.log_dir = str(tmp_path / "logs")
    return cfg


class _StopWithSignal:
    """Sends the process SIGTERM (systemctl stop) or SIGINT (Ctrl+C) after a few frames."""
    done = False

    def __init__(self, sig):
        self.sig, self.n = sig, 0

    def on_start(self, live):
        pass

    def on_step(self, live, frame, res, now):
        import os
        self.n += 1
        if self.n == 5:
            os.kill(os.getpid(), self.sig)

    def on_stop(self, live):
        pass


@pytest.fixture
def keep_signal_handlers():
    import signal
    saved = {s: signal.getsignal(s) for s in (signal.SIGTERM, signal.SIGINT)}
    yield
    for s, h in saved.items():
        signal.signal(s, h)


@pytest.mark.parametrize("signame", ["SIGTERM", "SIGINT"])
def test_a_clean_stop_is_not_a_restart(tmp_path, monkeypatch, keep_signal_handlers, signame):
    import signal
    from soundvision.app import run_live
    from soundvision.audio import RecordingAudio
    from soundvision.detector import NullDetector
    from soundvision.fakes import write_sim_video
    from soundvision.watchdog import CrashMarker
    monkeypatch.setenv("NOTIFY_SOCKET", str(tmp_path / "no-such-socket"))  # as under systemd
    video = write_sim_video(tmp_path / "v.avi", "approach_person", seconds=3.0)
    cfg = _live_cfg(tmp_path, video)
    code = run_live(cfg, hooks=[_StopWithSignal(getattr(signal, signame))], max_seconds=20,
                    fake_sensors=True, detector=NullDetector(), audio=RecordingAudio())
    assert code == 0
    assert not CrashMarker(cfg.system.log_dir).previous_run_crashed()
    audio = RecordingAudio()
    run_live(cfg, max_seconds=0.5, fake_sensors=True, detector=NullDetector(), audio=audio)
    assert any("soundvision ready" in t for t in audio.texts())
    assert not any("restarted" in t for t in audio.texts())


def test_a_stop_while_starting_is_not_a_restart(tmp_path, monkeypatch, keep_signal_handlers):
    """systemctl stop or Ctrl+C while the models load (several seconds on the Pi)."""
    import soundvision.live as live_mod
    from soundvision.app import run_live
    from soundvision.audio import RecordingAudio
    from soundvision.detector import NullDetector
    from soundvision.fakes import write_sim_video
    from soundvision.watchdog import CrashMarker
    video = write_sim_video(tmp_path / "v.avi", "approach_person", seconds=1.0)
    cfg = _live_cfg(tmp_path, video)

    def interrupted(*a, **k):
        raise KeyboardInterrupt
    monkeypatch.setattr(live_mod, "Live", interrupted)
    with pytest.raises(KeyboardInterrupt):
        run_live(cfg, fake_sensors=True, detector=NullDetector(), audio=RecordingAudio())
    assert not CrashMarker(cfg.system.log_dir).previous_run_crashed()


def test_a_crash_is_a_restart_under_systemd_but_not_by_hand(tmp_path, monkeypatch):
    from soundvision.app import run_live
    from soundvision.audio import RecordingAudio
    from soundvision.detector import NullDetector
    from soundvision.fakes import write_sim_video
    from soundvision.watchdog import CrashMarker
    video = write_sim_video(tmp_path / "v.avi", "approach_person", seconds=1.0)
    cfg = _live_cfg(tmp_path, video)
    CrashMarker(cfg.system.log_dir).set()            # the last run died (crash, OOM, watchdog)
    monkeypatch.setenv("NOTIFY_SOCKET", str(tmp_path / "no-such-socket"))
    audio = RecordingAudio()
    run_live(cfg, max_seconds=0.5, fake_sensors=True, detector=NullDetector(), audio=audio)
    assert any("soundvision restarted" in t for t in audio.texts())
    CrashMarker(cfg.system.log_dir).set()
    monkeypatch.delenv("NOTIFY_SOCKET")
    audio = RecordingAudio()
    run_live(cfg, max_seconds=0.5, fake_sensors=True, detector=NullDetector(), audio=audio)
    assert any("soundvision ready" in t for t in audio.texts())


# ---------------------------------------------------------------------------
# d) a USB sound card plugged in after start-up


class FakeSoundDevice:
    """Stands in for the sounddevice module. Like PortAudio, it sees a newly
    plugged card only after _terminate() + _initialize()."""

    def __init__(self, default_works=False):
        self.plugged = []           # what is physically there
        self.seen = []              # what PortAudio has scanned
        self.default_works = default_works
        self.streams = []
        self.restarts = 0

    def plug(self, name):
        self.plugged.append({"name": name, "max_output_channels": 2})

    def query_devices(self, device=None, kind=None):
        if device is None:
            return list(self.seen)
        return self.seen[device]

    def _terminate(self):
        self.seen = []

    def _initialize(self):
        self.restarts += 1
        self.seen = list(self.plugged)

    def OutputStream(self, device=None, **kw):
        if device is None and not self.default_works:
            raise RuntimeError("Error querying device -1")
        fake = self

        class _Stream:
            def __init__(self):
                self.device, self.closed = device, False

            def start(self):
                fake.streams.append(self)

            def stop(self):
                pass

            def close(self):
                self.closed = True
        return _Stream()


class _Speech:
    available = True

    def prewarm(self, phrases):
        pass

    def get(self, text):
        import numpy as np
        return np.zeros(100, np.float32)

    def cached(self, text):
        return self.get(text)


def _audio(sd, cards, recheck_s=0.02):
    from soundvision.audio.system import AudioSystem
    cfg = load_config(None).audio
    return AudioSystem(cfg, speech=_Speech(), sd=sd, card_names=lambda: list(cards), recheck_s=recheck_s)


def _wait(cond, timeout=3.0):
    import time
    end = time.monotonic() + timeout
    while not cond() and time.monotonic() < end:
        time.sleep(0.01)
    return cond()


def test_sound_card_plugged_in_later_is_used_and_says_audio_ready(caplog, capsys):
    import logging
    sd, cards = FakeSoundDevice(default_works=False), []
    audio = _audio(sd, cards)
    with caplog.at_level(logging.DEBUG, logger="soundvision.audio.system"):
        audio.start()
        assert audio.print_text and audio._stream is None          # no output: alerts printed
        import time
        time.sleep(0.2)                                             # ten rechecks, card still missing
        assert sd.restarts == 0                                     # PortAudio left alone meanwhile
        errors = [r for r in caplog.records if r.levelno >= logging.WARNING]
        assert len(errors) == 2                                     # said once, not every recheck
        assert "looking for it every" in errors[1].getMessage()
        cards.append(" 1 [Device         ]: USB-Audio - USB Audio Device")
        sd.plug("USB Audio Device: - (hw:1,0)")
        assert _wait(lambda: audio._on_named)
    assert audio.device_name.startswith("USB Audio Device")
    assert not audio.print_text
    assert _wait(lambda: any(i.key == "audio_ready" for i in audio.mixer.queue))
    assert sd.restarts == 1
    audio.stop()


def test_sound_card_takes_over_from_the_default_output():
    sd, cards = FakeSoundDevice(default_works=True), []
    audio = _audio(sd, cards).start()
    assert audio._stream is not None and audio.device_name == "default device"
    assert not audio.print_text
    cards.append(" 1 [Device         ]: USB-Audio - USB Audio Device")
    sd.plug("USB Audio Device: - (hw:1,0)")
    assert _wait(lambda: audio._on_named)
    assert sd.streams[0].closed and not sd.streams[-1].closed
    assert sd.streams[-1].device == 0
    audio.stop()


def test_sound_card_there_at_start_needs_no_watching():
    sd, cards = FakeSoundDevice(), [" 1 [Device ]: USB-Audio - USB Audio Device"]
    sd.plug("USB Audio Device: - (hw:1,0)")
    sd._initialize()
    audio = _audio(sd, cards).start()
    assert audio._on_named and audio._watcher is None and not audio.print_text
    audio.stop()


def test_a_card_linux_lists_but_portaudio_cannot_open_yet_is_tried_again():
    sd, cards = FakeSoundDevice(default_works=True), [" 1 [Device ]: USB-Audio - USB Audio Device"]
    audio = _audio(sd, cards).start()                    # listed, but PortAudio doesn't have it yet
    assert _wait(lambda: sd.restarts >= 2)
    assert audio._stream is not None                     # back on the default meanwhile
    sd.plug("USB Audio Device: - (hw:1,0)")
    assert _wait(lambda: audio._on_named)
    audio.stop()


# ---------------------------------------------------------------------------
# Item 6: the steps/zebra check beside the main loop


def _ground_frames(n_scenes=3):
    """Frames walking toward real-looking stairs, flat paving and a zebra (simscenes)."""
    import math
    import numpy as np
    from soundvision.geometry import CameraModel, GroundModel
    from soundvision.simscenes import GroundRenderer, flat_cases, stair_cases
    from soundvision.types import Pose
    cfg = load_config(None)
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    out = []
    for sc in stair_cases(n_scenes) + flat_cases(n_scenes):
        rend = GroundRenderer(cam, 1.30)
        rng = np.random.default_rng(sc.seed)
        travelled, t = 0.0, 0.0
        while sc.start - travelled > 0.8:
            p = math.radians(10.0) + math.radians(1.5) * math.sin(11.3 * t)
            img = rend.render(sc, Pose(p, 0.0, True, t), travelled, rng)
            g = GroundModel(cam, 1.30)
            g.set_pose(Pose(p, 0.0, True, t))
            out.append((img, g, t))
            travelled += 0.08
            t += 1 / 15
    return cfg, out


def test_background_ground_check_gives_the_same_events_one_frame_later():
    from soundvision.modules.ground_patterns import BackgroundGroundPatterns, GroundPatternModule
    cfg, frames = _ground_frames()
    sync = GroundPatternModule(cfg.modules, cfg.corridor)
    bg = BackgroundGroundPatterns(GroundPatternModule(cfg.modules, cfg.corridor))
    want, got = [], []
    for i, (img, g, t) in enumerate(frames):
        want += [(i, e.key, tuple(e.fragments)) for e in sync.update(img, g, [], t)]
        got += [(i - 1, e.key, tuple(e.fragments)) for e in bg.update(img, g, [], t)]
        assert bg.wait_idle()
    got += [(len(frames) - 1, e.key, tuple(e.fragments)) for e in bg.update(frames[0][0], frames[0][1], [], 0)]
    bg.close()
    assert {k for _, k, _ in want} >= {"steps"}          # the frames do contain steps
    assert got == want


def test_background_ground_check_never_makes_the_step_wait():
    import time
    import numpy as np
    from soundvision.modules.ground_patterns import BackgroundGroundPatterns, GroundPatternModule
    from soundvision.types import ModuleEvent, Priority
    cfg, frames = _ground_frames(1)
    checked = []

    class Slow(GroundPatternModule):
        def check(self, gray, ground, mask_boxes, now):
            time.sleep(0.25)
            checked.append(now)
            return [ModuleEvent("steps", ["steps", "ahead"], Priority.INFO)]
    bg = BackgroundGroundPatterns(Slow(cfg.modules, cfg.corridor))
    img, g, _ = frames[0]
    worst = 0.0
    for i in range(12):
        t0 = time.perf_counter()
        bg.update(img, g, [(0, 0, 10, 10)], float(i))
        worst = max(worst, time.perf_counter() - t0)
        time.sleep(0.02)
    assert worst < 0.05                                    # the 0.25 s check never blocks
    assert bg.wait_idle()
    # the newest frame was checked; frames that came while it was busy were skipped, not queued
    assert checked[-1] == 9.0 and len(checked) < 4
    assert np.isfinite(bg.check_ms[-1]) and bg.check_ms[-1] >= 240
    bg.close()


def test_an_error_in_the_background_check_switches_the_feature_off():
    import numpy as np
    from soundvision.audio import RecordingAudio
    from soundvision.detector import NullDetector
    from soundvision.geometry import CameraModel
    from soundvision.modules.ground_patterns import BackgroundGroundPatterns
    from soundvision.pipeline import Pipeline
    from soundvision.sensors.imu import PoseSource
    cfg = load_config(None, {"system": {"log_alerts": False}})
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    pipe = Pipeline(cfg, cam, NullDetector(), RecordingAudio(), PoseSource(cfg.mount, None), 0.0,
                    read_hw=False, ground_in_background=True)
    assert isinstance(pipe.patterns, BackgroundGroundPatterns)

    def broken(*a):
        raise RuntimeError("broken")
    pipe.patterns.module.check = broken
    frame = np.full((cfg.camera.height, cfg.camera.width, 3), 120, np.uint8)
    t = 0.0
    for _ in range(3):
        pipe.step(frame, t)
        t += 0.07
    pipe.patterns.wait_idle() if pipe.patterns else None
    for _ in range(2):
        pipe.step(frame, t)
        t += 0.07
    assert pipe.patterns is None and "steps and zebra crossings" in pipe.dropped
    pipe.close()


def test_the_simulator_still_checks_the_ground_inside_step():
    from soundvision.audio import RecordingAudio
    from soundvision.detector import NullDetector
    from soundvision.geometry import CameraModel
    from soundvision.modules.ground_patterns import GroundPatternModule
    from soundvision.pipeline import Pipeline
    from soundvision.sensors.imu import PoseSource
    cfg = load_config(None, {"system": {"log_alerts": False}})
    cam = CameraModel(cfg.camera.width, cfg.camera.height, cfg.camera.diag_fov_deg)
    pipe = Pipeline(cfg, cam, NullDetector(), RecordingAudio(), PoseSource(cfg.mount, None), 0.0,
                    read_hw=False)
    assert type(pipe.patterns) is GroundPatternModule


def test_the_quicker_steps_decision_matches_the_full_fit():
    """looks_like_steps skips work that cannot change its answer: check that
    the answer and distance are those of the full fit, on random and real edges."""
    import random
    from soundvision.modules import ground_patterns as gp

    def full(edges, h, signs):
        fit = gp.fit_stairs(edges, h, signs)
        if fit is None:
            return False, None
        r, d, f0, score, flat, n = fit
        ok = n >= 3 and score >= 1.5 and score >= flat + 0.3
        return ok, (f0 if ok else None)

    rng = random.Random(3)
    cases = []
    for _ in range(60):
        n = rng.randint(2, 12)
        edges = sorted(rng.uniform(0.6, 6.5) for _ in range(n))
        cases.append((edges, [rng.choice([-1, 1]) for _ in edges], rng.choice([1.2, 1.3, 1.4])))
    for start, r, d in ((1.5, 0.15, 0.30), (2.0, 0.17, 0.26), (2.5, 0.12, 0.35)):   # stairs
        edges, signs = [], []
        for k in range(5):
            for z, s in ((k * r, 1), ((k + 1) * r, -1)):
                edges.append((start + k * d) * 1.3 / (1.3 - z))
                signs.append(s)
        cases.append((edges, signs, 1.3))
    cfg, frames = _ground_frames(2)
    for img, g, _ in frames[::3]:
        import cv2
        bev = gp.bird_eye(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), g)
        if bev is not None:
            e, s = gp.step_edges_signed(bev, cfg.corridor.half_width_m + 0.2, g.h)
            cases.append((e, s, g.h))
    yes = 0
    for edges, signs, h in cases:
        got = gp.looks_like_steps(edges, h, signs)
        assert got == full(edges, h, signs), edges
        yes += got[0]
    assert yes >= 3                                       # some of them are steps


def test_time_pipeline_can_play_a_video_at_the_camera_pace(tmp_path):
    import time
    import time_pipeline as tp
    from soundvision.fakes import write_sim_video
    video = write_sim_video(tmp_path / "v.avi", "approach_person", seconds=1.0)
    cam = tp.EveryFrameVideo(video, fps=20.0).start()
    t0 = time.monotonic()
    for _ in range(11):
        frame, _ = cam.latest()
        assert frame is not None
    assert time.monotonic() - t0 == pytest.approx(0.5, abs=0.08)        # 10 gaps of 50 ms
    cam.stop()
    line = tp.background_line([20.0, 30.0, 40.0])
    assert "3 checks" in line and "30.0 ms on average" in line and "40.0 ms at worst" in line
    assert tp.background_line([]) is None
    assert tp.parse_args(["--video", "x.avi", "--video-fps", "19.4"]).video_fps == 19.4
