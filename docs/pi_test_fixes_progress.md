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

- [ ] 1. Map. Read deploy/install.sh, tools/check_hardware.py, soundvision/monitors.py, capture.py, live.py, app.py, audio/system.py, modules/ground_patterns.py, the alert engine and its repeat suppression, and tools/time_pipeline.py. Write in the progress file where each problem (a-f) comes from.
- [ ] 2. I2C and UARTs (a). Make install.sh load i2c-dev at every boot (e.g. /etc/modules-load.d/i2c-dev.conf, or raspi-config nonint do_i2c 0), so /dev/i2c-1 exists after install + reboot. While there, check that uart0 (GPIO 14/15) and uart2-pi5 (GPIO 4/5) create the device names config.yaml expects, and that no serial console uses those pins. install.sh must stay safe to run again. In check_hardware.py system, add a FAIL line, with the command that fixes it, if /dev/i2c-1 or either UART device is missing.
- [ ] 3. False "camera not working" (b). No camera alarm until the first frame has arrived, or until a start-up grace period of about 10 s has passed with no frame at all. After the first frame, keep the current 1.5 s rule. Add tests for: slow start (no alarm), camera never starts (alarm after the grace period), camera stops later (alarm after 1.5 s).
- [ ] 4. False "restarted" (c). Find out how a restart is detected. A clean systemctl stop, a Ctrl+C, or a manual run must say "ready". Only a real crash or watchdog restart says "restarted". Add a test.
- [ ] 5. Sound card (d). If the USB sound card is missing at start, log it once clearly (no repeated errors), print alerts as now, and check for it again every ~5 s. Switch to it as soon as it's plugged in, and play a short "audio ready" message. Test with a fake device list.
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

## Log

