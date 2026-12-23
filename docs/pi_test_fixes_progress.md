# Fixes from the first Pi test: progress

Any session can carry on from this file alone. Start at the first unticked
item; don't redo ticked ones. After each item: tick it, add one line saying
what was done and the numbers measured, commit, push.

## Task (as given)

TASK: Fix every problem found in SoundVision's first real test on the Raspberry Pi (repo JeremiahYao/soundvision). Python only, no C++.

CONTEXT (from the Pi test on 23 Dec 2026)
- Hardware: Raspberry Pi 5 1 GB, AI HAT+ 13 TOPS, Active Cooler, Camera Module 3 Wide on CAM/DISP. Raspberry Pi OS Lite 64-bit (Trixie), Python 3.13.5, libcamera 0.8.0. Power bank: throttled 0x0, CPU 45-57 C.
- NOT connected yet: tilt sensor (GY-521), ultrasonic (A02YYUW), radar (LD2450), USB sound card. Everything must be testable with fakes.
- tools/time_pipeline.py, camera pointed at a busy scene on a desk (not worn):
  - Normal mode: 19.4 fps average, 9.0 fps in the slowest 1%. Photo to sound 52 ms average, 106 ms p95. AI chip 16.2 ms/frame. Python 30.3 ms/frame, of which "Ground patterns (steps, zebra)" is 27.2 ms mean (median 0, p95 86.7, max 109.7): it runs every 3rd frame (ground_check_every=3) and takes ~90 ms each time. Every other Python stage adds up to ~3 ms.
  - --depth hailo: 14.9 fps average, 6.9 fps slowest 1%. Photo to sound 74 ms average, 139 ms p95. Ground patterns 23.4 ms mean.
- Problems seen in the log:
  a) "ERROR soundvision.live: IMU not available: No such file or directory: '/dev/i2c-1'". deploy/install.sh adds dtparam=i2c_arm=on but never loads the i2c-dev module, so /dev/i2c-1 never exists.
  b) "[SYSTEM] camera not working" was announced at the start of BOTH runs, although the camera worked. Probably monitors.py's 1.5 s rule fires before the first frame arrives.
  c) The first run announced "[SYSTEM] soundvision restarted", the second "soundvision ready". The only difference: the systemd service had been stopped with `sudo systemctl stop soundvision` before the first run. A clean stop or a manual start must not count as a restart.
  d) No sound card: "audio device containing 'USB' not found; using default" then "no audio output (Error querying device -1)". Nothing happens if it's plugged in later.
  e) About 80 spoken alerts in 180 s, e.g. the same person as "ahead left very close", "ahead very close", "ahead right very close" in turn, and about 25 "[URGENT] stop". Some of this comes from the desk setup (not at chest height, no tilt sensor, objects on a screen ~1 m away), but the team finds it too noisy.
  f) The output is flooded with libcamera INFO/WARN lines.

STEP 0 - RESUME CHECK (do this first, every time you start or are told to continue)
- Fetch the repo. If branch `pi-test-fixes` exists and has `docs/pi_test_fixes_progress.md`, check out that branch, read the file, and carry on from the first unticked item. Don't redo ticked items.
- If not, create `pi-test-fixes` from main and create `docs/pi_test_fixes_progress.md` containing this whole task text plus the checklist below, all unticked. Commit and push.
- After finishing EACH item: tick it, add one line saying what you did and the numbers you measured, commit, push. Never leave more than one item's work uncommitted, so a new session can carry on from that file alone if credits run out.

RULES
- Don't touch casing/.
- Don't change config defaults or warning thresholds unless an item above says so, and back every such change with a test.
- With timing off, behaviour must be identical apart from the fixes above.
- No heavy new dependencies.

When everything is ticked, finish with a short plain-English message for a student: what changed for each problem (a-f) and item 8, the before/after numbers, and the exact commands to run on the Pi afterwards (pull, rerun install.sh, reboot, check_hardware.py system, both time_pipeline runs).

## Checklist

- [x] 1. Map. Read deploy/install.sh, tools/check_hardware.py, soundvision/monitors.py, capture.py, live.py, app.py, audio/system.py, modules/ground_patterns.py, the alert engine and its repeat suppression, and tools/time_pipeline.py. Write in the progress file where each problem (a-f) comes from.
- [x] 2. I2C and UARTs (a). Make install.sh load i2c-dev at every boot (e.g. /etc/modules-load.d/i2c-dev.conf, or raspi-config nonint do_i2c 0), so /dev/i2c-1 exists after install + reboot. While there, check that uart0 (GPIO 14/15) and uart2-pi5 (GPIO 4/5) create the device names config.yaml expects, and that no serial console uses those pins. install.sh must stay safe to run again. In check_hardware.py system, add a FAIL line, with the command that fixes it, if /dev/i2c-1 or either UART device is missing.
- [x] 3. False "camera not working" (b). No camera alarm until the first frame has arrived, or until a start-up grace period of about 10 s has passed with no frame at all. After the first frame, keep the current 1.5 s rule. Add tests for: slow start (no alarm), camera never starts (alarm after the grace period), camera stops later (alarm after 1.5 s).
- [x] 4. False "restarted" (c). Find out how a restart is detected. A clean systemctl stop, a Ctrl+C, or a manual run must say "ready". Only a real crash or watchdog restart says "restarted". Add a test.
- [x] 5. Sound card (d). If the USB sound card is missing at start, log it once clearly (no repeated errors), print alerts as now, and check for it again every ~5 s. Switch to it as soon as it's plugged in, and play a short "audio ready" message. Test with a fake device list.
- [ ] 6. Stairs/zebra check speed. First profile ground_patterns on a 360x640 frame: which lines take the time? Then make sure obstacle warnings never wait for it. Options, in order of preference:
    (1) make it faster with identical results: vectorise, avoid repeated work, look only at the part of the image that can contain the ground;
    (2) run it on the latest frame in a background worker, so step() never blocks on it.
    Keep in mind: Python threads only help if the heavy work happens inside numpy/OpenCV calls (they release the GIL); pure-Python loops in a thread would still slow the main loop. RAM is 1 GB, so avoid a second process unless nothing else works. Numba only if it installs cleanly with pip on Raspberry Pi OS Trixie (aarch64, Python 3.13); otherwise don't use it.
    The stairs and zebra results must not change: all existing tests and simulator scenarios pass, and the stairs/zebra scenarios warn at the same distance or earlier (report before and after). Measure before and after on this machine with tools/time_pipeline.py --laptop --video and --compare, and report the ms.
- [ ] 7. Alert noise (e).
    (a) Add alert statistics to the time_pipeline summary: alerts per minute, broken down by type and priority, and how many were repeats of the same tracked object within 10 s.
    (b) Check the repeat suppression. Does a tracked object announce again just because its direction word (left/ahead/right) or distance word changes? If so, key the suppression on the track: re-announce only when it moves into a closer distance band, after a cool-down, or when it's a different object. Add hysteresis so an object on the border between left and ahead doesn't flip back and forth.
    (c) If the tilt sensor is missing at start, say "tilt sensor not working" once as a system message, so the user knows distances may be off.
    NEVER delay or suppress an URGENT stop for a new or closer hazard. All existing safety tests and simulator scenarios must still pass. Add tests for each new rule. Report the alert count before and after on the same video.
- [ ] 8. Simulator at the measured speeds. Run python -m soundvision --sim all --fps N for N = 19.4, 14.9, 9.0 and 6.9, with both configs. Record pass/fail per scenario in the progress file. If anything fails at 14.9 or above, find out why and report it; don't loosen thresholds to make it pass.
- [ ] 9. Quieter output (f). Hide libcamera INFO/WARN lines in the app and the tools (set LIBCAMERA_LOG_LEVELS before picamera2 is imported), unless --verbose is given.
- [ ] 10. Finish. Run the full test suite, the Tk app tests, and all scenarios with both configs; everything must pass. Update README and docs/first-pi-test.md for anything that changed (the I2C fix, how to read the alert statistics). Open a PR to main titled "Fixes from the first Pi test". Don't merge it.

## Where each problem comes from (item 1)

**a) No /dev/i2c-1.** `deploy/install.sh` adds `dtparam=i2c_arm=on` to `/boot/firmware/config.txt`. That turns the I2C controller on (GPIO 2/3), but the `/dev/i2c-N` files only appear when the `i2c-dev` kernel module is loaded, and nothing loads it: not `/etc/modules`, not `/etc/modules-load.d`, not `raspi-config`. `live.py` then fails opening `MPU6050` (`smbus2.SMBus(1)` → `/dev/i2c-1`), logs "IMU not available" and carries on with the configured tilt. UARTs: `dtparam=uart0=on` makes `/dev/ttyAMA0` on GPIO 14/15, and `dtoverlay=uart2-pi5` makes `/dev/ttyAMA2` on GPIO 4/5. These match config.yaml's `ultrasonic.port` and `radar.port`. On the Pi 5 the serial console goes to the debug connector (`ttyAMA10`). It would use GPIO 14/15 only if `cmdline.txt` had `console=ttyAMA0` or config.txt had `dtparam=uart0_console`, and install.sh checks neither. `check_hardware.py system` checks memory, zram, SD card and power, but not the device files.

**b) False "camera not working".** `Monitors.__init__` sets `_camera_last_ok = start_time` (the moment `Live` started, before the models load). In `update()`, a frame of `None` (from `camera.latest()` timing out, or `NoCamera`) gives `camera_ok = now - _camera_last_ok < 1.5`. Live start-up (Hailo models, voice, camera start) takes longer than 1.5 s, and the first `latest()` call waits up to 1 s for the first frame. So the first `None` frame after start-up comes more than 1.5 s after `start_time`, and the alarm goes off before any frame has arrived. The alert engine's `system_cooldown_s` (45 s) then stops it repeating.

**c) False "restarted".** `app.run_live` uses `watchdog.CrashMarker`, a file `logs/running.marker`. It is created at start and deleted only when the loop ends with exit code 0, at the very end of the `finally`. If the file is there at the next start, the run says "soundvision restarted". It is left behind whenever the process ends some other way than a clean loop exit:
- the marker is set before `Live()` is built and before the SIGTERM/SIGINT handlers are installed (and outside the `try`). A `systemctl stop` (SIGTERM) or Ctrl+C (KeyboardInterrupt) during start-up, which loads the models and voice for several seconds, kills the process with the marker left;
- an exception in `live.stop()` skips `marker.clear()`;
- systemd's SIGKILL after the stop timeout.

The service and a manual run share the same file (`WorkingDirectory` is the repo, `log_dir` is `logs`), so a service stopped like that makes the next manual run say "restarted". A manual run (no systemd) can never be an automatic restart, but the code doesn't check for that.

**d) Sound card.** `AudioSystem.start()` → `_open_stream()`: no device whose name contains `audio.device` ("USB") → warning "not found; using default" → `sd.OutputStream(device=None)` on a Pi without any sound output raises "Error querying device -1" → `print_text = True` for good. Nothing looks again. PortAudio only reads the device list when it starts (`Pa_Initialize`), so a card plugged in later is invisible unless PortAudio is restarted (`sd._terminate(); sd._initialize()`).

**e) Too many alerts.** `alerts.AlertEngine.update`, part 3: the repeat suppression of corridor warnings is keyed on `f"{label}|{side}"` (what is said), not on the track. `Obstacle.side` is a hard threshold at lateral ±0.35 m, with no hysteresis. A person near the border, or whose box jitters at ~1 m on a screen, flips between left/ahead/right, and each new side is a new key, so it is announced again at once. `warn_repeat_s` (6 s) then repeats each key, and a new closer distance word also re-announces. URGENT "stop": `urgent_cooldown_s` 2.5 s between any two stops. On the desk, objects ~1 m away in the corridor with a closing speed from box-size noise give ttc < 1.5 s, so "stop" every few seconds is the rule working on bad input (camera not at chest height, no tilt sensor). Item 7 must not change that rule. The tilt sensor missing is only logged ("IMU not available"), never said.

**f) libcamera log lines.** libcamera writes INFO/WARN to stderr from C++ when Picamera2 starts the camera (`capture.PiCamera._open` imports `picamera2`; `check_hardware.py camera` does the same). Its level is set by the environment variable `LIBCAMERA_LOG_LEVELS`, read when libcamera starts, and nothing sets it.

**Item 6 context (ground patterns):** `GroundPatternModule.update` runs every `modules.ground_check_every` (3) frames, inside `Pipeline.step`. It does a bird's-eye warp, a zebra score, step edges, then `fit_stairs`: a search over stair models with Python loops. To be profiled in item 6.

**Timing tool:** `tools/time_pipeline.py` runs `app.run_live` with `soundvision/timing.py` on. Its summary doesn't count alerts yet (item 7a).

## Log

- Item 1: read the files and wrote the map above.
- Item 2: install.sh writes /etc/modules-load.d/i2c-dev.conf (overwrite, safe to rerun) and runs modprobe i2c-dev. It removes `dtparam=uart0_console` and any `console=ttyAMA0/ttyAMA2` from cmdline.txt (keeping console=serial0, which is the debug connector ttyAMA10 on the Pi 5), and disables serial-getty on ttyAMA0/2. UART names checked: uart0 → /dev/ttyAMA0 (GPIO 14/15), uart2-pi5 → /dev/ttyAMA2 (GPIO 4/5), matching config.yaml. check_hardware.py system now prints OK/FAIL (with the fix command) for /dev/i2c-1, both UART ports and a serial console on them; n/a off the Pi. 6 tests in tests/test_pi_fixes.py.
- Item 3: monitors.py: before the first frame, "camera not working" only after CAMERA_START_GRACE_S = 10 s from the first update (the main loop's start); after the first frame, the old 1.5 s rule (CAMERA_GAP_S). 4 tests (slow start, never starts, stops later, whole pipeline with 3 s of no frames). The old code fails 3 of them. Full suite 320 passed, 1 skipped, 2 xfailed; --sim all 38/38 with both configs. (One run of tests/test_pi_kit.py failed once on this busy machine and then passed 12 times, with and without the change: timing-sensitive, not caused by it.)
- Item 4: a restart was detected by the file logs/running.marker, left behind whenever a run didn't reach the end of a clean loop exit. A stop in the loop was already clean (the test passes on the old code), but a SIGTERM or Ctrl+C during start-up (models loading, before the handlers were installed) killed the process with the marker left, and so did an error in live.stop(). The service and manual runs share the file, so the next manual run said "restarted". Now the signal handlers go in before the marker and the slow start-up, an interrupted start-up clears the marker, the marker is cleared even if stopping a part fails, and watchdog.restart_words() says "restarted" only when the marker is there AND systemd started us (NOTIFY_SOCKET set). A run started by hand always says "ready". 5 tests (words; SIGTERM and SIGINT in the loop; Ctrl+C during start-up; crash under systemd vs by hand). The old code fails 2 of them. Full suite passes.
- Item 5: audio/system.py: if the card named by audio.device ("USB") is missing at start, it logs once ("sound card 'USB' not found: looking for it every 5 s"), and the default output or printed alerts work as before. A watcher thread reads Linux's card list (/proc/asound/cards, no PortAudio work) every 5 s (RECHECK_S). Only once the card is listed does it restart PortAudio (sd._terminate/_initialize, the only way it sees a new device) and open the card. Then it prints alerts again only if needed and says "audio ready". A card listed but not openable yet goes back to the default and is tried again; failures go to debug, so errors aren't repeated. 4 tests with a fake sounddevice (plugged later with no output, plugged later with a default output, there at start, listed but not ready).
