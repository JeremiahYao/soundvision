# Overnight reliability report — 2026-12-31

This report covers cloud work only. Nothing here was checked on the Raspberry
Pi, the AI HAT+, the camera, the sensors, the buttons or the earpiece (see
section 10). Simulator and cloud test results do not show that SoundVision
is safe to use in the real world.

## 1. Starting commit and branch

- Branch: `overnight/reliability-2026-12-31`, made from `origin/main`.
- Starting commit: `d71f181928cb17765806fc046473db1b7b4362b9` (merge of
  JeremiahYao/soundvision#18, messy camera).
- The working tree was clean at the start. No user changes were found or
  touched.
- `CLAUDE.md` is at `soundvision/CLAUDE.md`, inside the package, not at the
  repository root. It came in with commit `0a294c3` ("Add files via upload").

**Where the docs and the code disagree** (reported, not changed):
- `CLAUDE.md` says the README documents 416 tests and that CI runs the
  simulator with default settings and `config.yaml`. The current README says
  455 tests. The current CI also runs a third pass, `--sim all --camera messy`.
- `CLAUDE.md` calls the rear radar a v2 capability. `config.yaml` has
  `radar: enabled: true`, with the comment "listed as v2 in the design doc".

## 2. Areas inspected

- **Pipeline and main loop:** `pipeline.py`, `app.py` (`run_live`), `live.py`,
  `watchdog.py`.
- **Perception:** `perception.py`, in full: the camera obstacles, the
  ultrasonic tracking and hold, and the "path clear" confidence.
- **Alerts:** `alerts.py` ("path clear", the "what's ahead" button) and the
  STOP path (already reviewed in JeremiahYao/soundvision#18).
- **Sensors:** `ultrasonic.py`, `serial_reader.py`, `radar.py`, `imu.py`
  (`MPU6050`, `PoseSource`).
- **Health:** `monitors.py`.
- **Audio:** `audio/system.py` (mixer, compose thread, sound-card recovery)
  and `audio/tts.py` (speech cache and backends).
- **Simulator and tests:** the simulator scenarios (`sim.py`, `_step_out`),
  `tests/test_messy_scenarios.py` (how stops are classified), the replay
  fixtures (`tests/replays/sim_glass_door`, `sim_person_mid_walk`) and
  `.github/workflows/tests.yml`.

## 3. Baseline (before any change, commit d71f181)

These are the commands CI runs (`.github/workflows/tests.yml`). Python 3.13,
numpy 2.5.3, opencv-python 5.1.0.95, pytest 9.1.1, pyflakes 4.1.0.

| Command | Result |
|---|---|
| `pyflakes soundvision tools tests` | clean (exit 0) |
| `python -X faulthandler -m pytest -q` | **453 passed, 1 skipped, 2 xfailed** (7 min 30 s) |
| `python -m soundvision --sim all --config none` | 42/42 scenarios passed |
| `python -m soundvision --sim all --config config.yaml` | 42/42 scenarios passed |
| `python -m soundvision --sim all --camera messy --config none` | 42/42 scenarios passed |

There were no failures in the baseline. The skip and the two xfails were
there before; I did not touch them.

## 4. Candidate defects investigated

| # | Area | Finding | Status |
|---|---|---|---|
| 1 | B/C, logs | An `OSError` from writing the alert log (full SD card) ends the main loop | **Confirmed, fixed** |
| 2 | C, start-up | The crash marker can't be written (full or read-only card): start-up ends | **Confirmed, fixed** |
| 3 | C, ultrasonic | A reading nearer than `min_m` (0.25 m) counts as "no reading" while the sensor still vouches: "path clear" while standing 0.20 m from a glass door | **Confirmed, fixed** (the "path clear" part only) |
| 4 | D, audio | One exception in the audio compose thread silences every later uncached alert | **Confirmed, fixed** |
| 5 | A, STOP | The old report's false "stop" for pedestrians walking past | **Does not reproduce** (0 in 30 seeds, both cameras) |
| 6 | A, STOP | Messy camera: early "stop"s, repeats within 3 s, and some late `step_out_toward` stops | Known from JeremiahYao/soundvision#18; **left for human review** |
| 7 | C, sensors | A sensor that fails mid-run (ultrasonic, radar, IMU) is never said, only logged | Suspected gap; **left for human review** |
| 8 | C, serial | `SerialReader` never reopens a port after a read error, and logs a warning every 0.5 s while it is broken | Suspected; **left for human review** |
| 9 | D, audio | The urgent fast path builds the sound in the main loop's thread: an exception there would still end the loop | Suspected, no trigger found; **left for human review** |

## 5. Evidence and root causes

### 1. A failing alert-log write crashes the main loop

- **Repro:** give the Pipeline an alert log whose `write` raises
  `OSError(28, "No space left on device")`, then say "stop".
- **Before the fix:** `Pipeline.step()` / `say()` raised. The alert had
  already been handed to audio, but the frame's later alerts were not.
  `run_live` then caught the error as "pipeline crashed", said "system error,
  restarting" and exited with code 1. systemd restarts the service onto the
  same full card, so it crashes again at the first alert. The result is a
  crash loop with no obstacle warnings between restarts.
- **Root cause:** `Pipeline._log` wrote and flushed with no error handling.
  The log is optional; the warnings are not.

### 2. The crash marker stops start-up

- **Repro:** make `logs/running.marker` a directory, so it can't be written.
  This is deterministic even as root.
- **Before the fix:** `run_live` raised `IsADirectoryError` from
  `CrashMarker.set()`. That runs before the main loop's `try`, so the device
  never started. A full card gives `ENOSPC` at the same place.
- **Root cause:** `CrashMarker.set()` and `.clear()` didn't handle `OSError`.

### 3. "Path clear" while standing at a glass door

- **Repro:** the real `Pipeline` and `Ultrasonic` classes, with no camera
  detections (glass) and a sharp, well-lit frame. The ultrasonic readings
  close at 0.8 m/s, then stay at 0.20 m (the user stops 20 cm from the door).
- **Before the fix:** "obstacle ahead near", "very close", "stop" at 1.53 s,
  then **"path clear" at 5.40 s**. Pressing "what's ahead" at 9 s also said
  **"path clear"**.
- **With the user stopping at 0.30 m:** the device keeps saying "obstacle
  ahead very close", as it should.
- **Root cause:**
  - `Ultrasonic.latest()` returns None for a reading below `min_m`, so it is
    not an obstacle.
  - `is_working()` only looks at the time of the reading, so the sensor still
    counted as able to vouch for "path clear" (`perception.build`,
    `can_vouch`).
  - After the 1.5 s hold ran out, the corridor was empty and "path clear"
    followed 3 s later.
  - A fresh reading that close is a sensor reporting something right in
    front, not missing data. It must not support "path clear".

### 4. The audio compose thread dies on one error

- **Repro:** an `AudioSystem` with a speech cache whose `get` raises for one
  phrase. Play that alert, then "person ahead".
- **Before the fix:** the `audio-compose` thread was dead, "person ahead"
  never reached the mixer (it stayed queued in `_jobs`), and `busy()` stayed
  True for good.
- **Root cause:** `_compose_loop` had no exception handling. `SpeechCache.get`
  catches errors from synthesis, but not from loading, resampling or storing.
  Every WARNING and INFO alert whose words aren't cached goes through this one
  thread.

### 5. False "stop" for people walking past: not reproduced

I swept eight scenarios with the classification from
`tests/test_messy_scenarios.py` (`stop_report`), seeds 1–30,
with the clean and the messy camera. The scratch script isn't committed.

| Scenario (seeds 1–30) | clean: fail / early / repeat / late | messy: fail / early / repeat / late |
|---|---|---|
| person_passing (walking past) | 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 |
| clear_after_person | 0 / 0 / 0 / 0 | 0 / 1 / 0 / 0 |
| approach_person | 0 / 0 / 0 / 0 | 2 / 3 / 2 / 0 |
| person_walking_toward | 0 / 0 / 0 / 0 | 2 / 3 / 2 / 0 |
| step_out_25 | 0 / 0 / 0 / 0 | 5 / 6 / 5 / 0 |
| step_out_side | 0 / 0 / 0 / 0 | 5 / 6 / 5 / 0 |
| step_out_toward | 1 / 0 / 0 / 1 (seed 2, 0.04 m) | 5 / 0 / 0 / 5 (seeds 3, 12, 14, 15, 20: 0.16, 0.04, 0.40, 0.16, 0.28 m) |
| bicycle_fast | 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 |

- The walking-past false "stop" from the old report does not happen in the
  current code with either camera.
- The messy-camera failures are the pattern JeremiahYao/soundvision#18
  documented. An early "stop" (true TTC about 2.9 s) for someone who steps in
  and then stands, followed by a second "stop" close up, counts as both a
  repeat and an early stop.
- Messy `step_out_toward` stops are late by up to 0.40 m. PR #18 traced this
  to the detector missing the person for frames while they step in.
- These tie into the STOP thresholds and cooldowns, so I changed nothing
  (section 11).
- `step_out_25` and `step_out_side` give identical numbers. I checked one
  seed: both "stop"s come on the same frames (1.53 s, from the camera, before
  the two people's paths split, and at contact). It is not a bug.

## 6. Fixes and files changed

| File | Change |
|---|---|
| `soundvision/pipeline.py` | `_log`: on `OSError`/`ValueError`, log one warning, close the log, carry on without it. `close()` handles the same errors. The ultrasonic's `too_close` flag is passed to the scene builder. |
| `soundvision/watchdog.py` | `CrashMarker.set()`/`.clear()`: log an `OSError` instead of raising it. The only loss: a crash of that run isn't said as "restarted" next time. |
| `soundvision/sensors/ultrasonic.py` | New `Ultrasonic.too_close(now)`: the newest reading is fresh and below `min_m`. |
| `soundvision/perception.py` | `build(..., ultrasonic_too_close=False)`: when True, `clear_confident` is False. That blocks "path clear", both the announcement and the button. |
| `soundvision/audio/system.py` | `_compose_loop`: each fragment's speech and each alert are guarded. A failure is logged, and the rest of that alert and all later alerts still play. |
| `tests/test_reliability_faults.py` | New: 7 regression tests. |
| `OVERNIGHT_REPORT.md` | This report. |

**Not changed:** no threshold, STOP distance, TTC window, cooldown, hold,
`min_m`/`max_m` or config default; no test, scenario or pass criterion; the
README.

Fix 3 only ever stops a "path clear". It never adds, removes or delays a
"stop" or a warning. That is why it went in without waiting for review.

## 7. Regression tests added (`tests/test_reliability_faults.py`)

| Test | Before the fix | After |
|---|---|---|
| `test_full_disk_alert_log_does_not_stop_the_frame` | FAILED (`OSError`) | passed |
| `test_alert_log_still_written_when_the_disk_is_fine` | passed (guards the normal case) | passed |
| `test_device_starts_when_the_crash_marker_cannot_be_written` | FAILED (`IsADirectoryError`) | passed |
| `test_no_path_clear_when_the_echo_is_too_close_to_measure` | FAILED ("path clear" at 5.40 s) | passed |
| `test_path_clear_still_said_once_the_echo_is_gone` | FAILED* | passed |
| `test_too_close_reading` | FAILED (no method) | passed |
| `test_one_speech_failure_does_not_silence_later_alerts` | FAILED (thread dead) | passed |

\* On the old code, the false "path clear" at 5.40 s used up the one "path
clear" allowed after a warning. This test checks that the fix still lets a
real "path clear" through once the obstacle has gone.

"Before the fix" means each test was run in a separate worktree of
`d71f181`, with only the new test file copied in.

## 8. Results after the fixes

| Command | Result |
|---|---|
| `pyflakes soundvision tools tests` | clean |
| `python -m pytest -q tests/test_reliability_faults.py tests/test_pi_fixes.py` | 44 passed |
| `python -X faulthandler -m pytest -q` | **460 passed, 1 skipped, 2 xfailed** (7 min 24 s; baseline 453 + the 7 new tests) |
| `python -m soundvision --sim all --config none` | 42/42; output **byte-identical** to the baseline |
| `python -m soundvision --sim all --config config.yaml` | 42/42; byte-identical |
| `python -m soundvision --sim all --camera messy --config none` | 42/42; byte-identical |

- The replay tests (`tests/test_replays.py`, fixtures `sim_glass_door` and
  `sim_person_mid_walk`) run inside the full suite.
- No simulated alert changed, because no scenario stands within 0.25 m of
  something with "path clear" pending.

## 9. Checks not run, and why

- **`xvfb-run` for the Tk simulator-app tests:** the suite ran without
  `xvfb-run`. Whatever skip comes from the missing screen is the same skip as
  in the baseline. CI runs the suite under `xvfb-run`.
- **`tools/bench_modules.py` and `tools/time_pipeline.py`:** not run. No hot
  path changed beyond one lock and one comparison per frame (`too_close`).
  Laptop or cloud timings would not stand for the Pi anyway.
- **`tools/check_hardware.py` and every other hardware tool:** not run. There
  is no hardware in a cloud container.
- **CI on GitHub for this branch:** see section 12.

## 10. Hardware checks not performed (NOT PHYSICALLY VERIFIED)

None of the following was tested on real hardware:
- Raspberry Pi 5 and the Hailo-8L AI HAT+;
- Camera Module 3 Wide;
- A02YYUW ultrasonic sensor, including what it really reports below 0.25 m;
- LD2450 radar;
- GY-521/MPU-6050 IMU;
- the buttons;
- the USB sound card and earpiece (actual sound played);
- the power bank;
- systemd restart behaviour on a real full or read-only SD card.

The audio test checks that alerts are handed to the mixer queue, not that
sound comes out.

## 11. Remaining risks and unresolved findings (need human review)

1. **A reading below `min_m` is still not an obstacle** (finding 3). Fix 3
   only stops "path clear". Should a fresh reading under 0.25 m also give
   "obstacle ahead very close" or keep the "stop" hold? That changes
   ultrasonic STOP and warning behaviour, so it needs a person to decide, and
   it needs checking on the real sensor. Why `min_m` is 0.25 m (the sensor's
   blind zone? the user's own arm?) is not written down in the code.
2. **Messy-camera STOP timing** (finding 6). Over 30 seeds, `step_out_toward`
   is late in 5 runs (up to 0.40 m). There are early "stop"s and repeats in
   `approach_person`, `person_walking_toward`, `step_out_25` and
   `step_out_side`. The messy settings are still guesses until real boxes are
   measured (`time_pipeline.py --save-boxes`, then `box_noise.py`). Any fix
   needs threshold or cooldown changes.
3. **A sensor that fails mid-run is not said** (finding 7).
   - `SerialReader.error` and `MPU6050.error` are set but never read.
   - If the ultrasonic stops: "path clear" correctly stops, and STOP falls
     back to the camera alone, with nothing said.
   - If the IMU stops: distances silently use the configured mount angle, and
     the "adjust device" tilt check stops.
   - The README only promises start-up messages, so a mid-run message would
     be new user-facing behaviour.
4. **No reconnect for the serial sensors** (finding 8). After a read error
   `SerialReader` keeps calling `read` on the same port and logs a warning
   every 0.5 s (about 170,000 log lines a day). The UARTs are GPIO pins, so a
   read error probably means a wiring fault.
5. **Urgent fast path** (finding 9). `AudioSystem.play` builds urgent alerts
   whose words are cached in the main loop's thread. I found no way for it to
   fail with the current code. If it ever did, the main loop would restart.
6. **A crash marker that is a directory, or can't be removed,** makes every
   start under systemd say "soundvision restarted". This is harmless but
   misleading.

## 12. Commits and branch status

- Branch `overnight/reliability-2026-12-31`, based on `d71f181`. Commits:
  - `8dbc0e4`: the four fixes and `tests/test_reliability_faults.py`;
  - the commit after it: this report.
- **Push: not done.** GitHub refused it (HTTP 403: "Claude doesn't have
  GitHub access to JeremiahYao/soundvision for your organization"). That was
  4 tries with backoff, plus one more after re-attaching the repository. The
  commits exist only in this cloud session's container. They are lost if the
  container is reclaimed before access is fixed and the branch is pushed.
  CI has not run on them.
- No pull request was opened, nothing was merged, and no force-push was made.

## 13. Recommended human review

1. Read the four fixes (`git diff d71f181`); each is under 20 lines.
2. Decide on finding 3's follow-up (section 11, item 1) after checking what
   the A02YYUW reports between 3 and 25 cm on the real sensor.
3. On the Pi, check fixes 1 and 2 on a real full card. For example, fill a
   spare SD card, start the service, check it says "soundvision ready" and
   warns, and check `soundvision.log` says "alert log switched off".
4. Decide whether a sensor lost mid-run should be said (section 11, item 3).
5. Record real boxes and replace the messy-camera guesses before tuning
   anything for section 11, item 2.
