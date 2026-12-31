# Messy camera: progress

To continue: read this file on branch messy-camera and carry on from the first
unfinished step. After each step: run the tests, tick it, add its results to
the log, commit, push. Open the PR when step 6 is done.

## Task (as given)

SoundVision repo (JeremiahYao/soundvision). PR #17 (crash fix + timing tool rates) is merged into main. Branch from main: messy-camera.

PROBLEM: the simulator's camera boxes are too clean (±2 px wobble only). On the real Pi, boxes jump in size, flicker and merge. That caused a ZeroDivisionError crash on day one that 414 tests missed, and real runs give false "stop"s. A quick test with messier boxes (jitter 6 px; 15% of frames the box top jumps to 0.3–1.3x the height; 5% the bottom moves up to 25%; 10% extra missed frames; 5% two boxes merge into one) reproduced the crash in bicycle_fast before the fix, and with the fix gave: false "stop" in person_passing (seeds 1 and 3), "stop" repeated within 3 s in step_out_25, step_out_side and approach_person, step_out_side 1 cm late.

DO, in order:
1. Box recorder: tools/time_pipeline.py --save-boxes writes boxes.csv in the run folder: time, frame number, track id, class, score, x1, y1, x2, y2 for every detection and its track. Test it.
2. tools/box_noise.py boxes.csv: measures from a real recording (a) wobble: px change frame to frame after a smooth fit, (b) how often a box's height jumps more than 25% in one frame and by how much, (c) flicker: seen, missed, seen again, (d) merges/ID switches. Prints them as SimSpecs settings, in plain words. Test it on a made-up boxes.csv.
3. "Messy camera" in the simulator: these effects as SimSpecs settings (defaults = the guesses above, to be replaced by measured ones), turned on with --sim all --camera messy. The normal (clean) mode stays as it is.
4. Run all scenarios, seeds 1–5, clean and messy. Fix the false "stop" for people walking past and the repeated "stop"s, without making any "stop" late in either mode. Both modes go in the tests (messy can be a slower test marked so CI still runs it).
5. Crash-proofing: search perception, tracker and alerts for every division or log that can get 0 or a negative from odd boxes, and guard it like MIN_TTC_S. Add a test that feeds camera_obstacles thousands of random odd boxes (zero height, huge jumps, off-picture, same time stamp twice) and must never raise.
6. Report: a table of crashes, false stops, late stops and repeats, clean vs messy, before vs after, and the full test count.

CONTINUE LOGIC: keep docs/messy_camera_progress.md with each step's status and results. After each step: run the tests, commit, push. If you stop (credits out), the next session starts with: "Read docs/messy_camera_progress.md on branch messy-camera and continue from the first unfinished step." Open the PR when step 6 is done.

## Steps

- [x] 1. Box recorder (time_pipeline --save-boxes -> boxes.csv), tested.
- [x] 2. tools/box_noise.py, tested on a made-up boxes.csv.
- [x] 3. Messy camera in the simulator (SimSpecs, --camera messy); clean unchanged.
- [x] 4. All scenarios, seeds 1-5, clean and messy: fix false stops for people walking past and repeated stops, no stop late; both modes in the tests.
- [x] 5. Crash-proofing guards + random odd-box test.
- [x] 6. Report table, full test count, PR.

## Log

- Started from main at bd22394 (PR #17 merged).
- Step 1: `python tools/time_pipeline.py --save-boxes` writes boxes.csv in the run folder (`BoxRecorder`, a run_live hook). Columns: t_s (seconds from the first frame), frame, track_id, class_id, label, score, x1, y1, x2, y2 (pixels). One row per detection with the track it was matched to; a frame with no detection gets one row with only t_s and frame, so a missed frame shows. Every frame, warm-up included. tests/test_box_tools.py: 2 tests (a fake detector with a person and a chair that comes every other frame: every frame present, empty rows, one track per object, two rows for a frame with two boxes; no file without the flag). Full suite: 418 passed, 1 skipped, 2 xfailed.
- Step 2: `python tools/box_noise.py boxes.csv` measures, per track:
  - (a) Wobble: each side edge against a robust straight line (Theil-Sen) through the 3 frames before and after. Reported as px and as the simulator's `box_jitter_px` (its edges move uniformly up to +-N px; N = 1.98 x the median residual, calibrated by Monte Carlo).
  - (b) Height jumps: the literal frame-to-frame share of height changes over 25%, plus each frame against the median of its neighbours. A jump is the top edge or the bottom edge, whichever moved more. Only boxes at least 8 x the wobble high are judged (20 x for 8% bottom moves): on a small box the wobble alone changes the height by 25%. The end of the range (`box_top_jump_lo/hi`, `box_bottom_jump_max`) is 2 x the mean beyond the threshold, because the simulator draws evenly; the single most extreme value is pushed out by wobble. The share is corrected for the part of the range that doesn't show as a jump.
  - (c) Flicker: frames missed between a track's first and last sighting, with gap lengths; `box_extra_miss_p` = that share - 3% (the simulator's own misses of large boxes).
  - (d) Merges: in frames where two tracks are close (seen before and after, near, neither covering the other), the share where one box covers 60% of the other and the other is missing. ID switches: a track ends and a new one of the same class starts within 15 frames in its place (IoU >= 0.3). ID switches are counted, not a setting.
  - Prints plain words and a block of SimSpecs settings. On made-up data made messy exactly as the simulator will be (the task's guesses: jitter 6, top 15% at 0.3-1.3x, bottom 5% up to 25%, misses 10%, merges 5%), over seeds 1-5 it finds jitter 6.2-6.3, top 0.137-0.153 at 0.28-0.32 to 1.37-1.43x, bottom 0.044-0.057 up to 0.26-0.28, misses 0.101-0.107, merges 0.027-0.074 (only ~400 close frames). A clean camera (jitter 2, nothing else) gives jitter 2.0 and 0 for the rest.
  - tests/test_box_tools.py: 6 more (3 seeds messy, clean, plain words, too little data). Full suite: 424 passed, 1 skipped, 2 xfailed.
- Step 3: SimSpecs has `box_top_jump_p/lo/hi`, `box_bottom_jump_p/max`, `box_extra_miss_p` and `box_merge_p`, all off by default. `CAMERAS["clean"]` is the simulator as it was; `CAMERAS["messy"]` (MESSY_CAMERA) holds the task's guesses. Use `SimSpecs.with_camera(name)` / `from_config(cfg, camera)`, `run_scenario(..., camera=)`, and on the command line `python -m soundvision --sim all --camera messy` (plus `--seed N`). In `SimWorld.detections`: extra miss; then a top jump (the height becomes lo..hi x, bottom kept) and a bottom jump (the bottom moves by up to +-max x the height); then the wobble; then close boxes merge (the box round both, the bigger one's class and score). The order matters: a jump first (the detector finds a different box) and then the wobble can make a far bicycle's box a few px high, which is what crashed the Pi. The other way round (an earlier version) never crashed in 1,680 runs. The messy draws happen only when a setting is on, so the clean camera's random numbers are unchanged.
  - Clean unchanged: `--sim all` at 19.4 and 6.9 fps and the default, both configs, is identical to PR #16's line for line (6 runs, 42/42).
  - The crash: with the code before PR #17's guard (90dc9c4 plus this simulator), messy bicycle_fast crashes with the Pi's ZeroDivisionError (camera_obstacles, `fwd / grow`) in 20 of 800 runs (seeds 1-200 x 19.4/15/9/6.9 fps; at 15 fps seeds 6, 87, 111, 127, 136). Main with the guard: 0 of 800. The clean camera, even without the guard: 0 of 400.
  - tests/test_messy_camera.py: 10 tests (settings; each effect alone; box_noise measures the simulated messy camera through the real tracker; with the guard switched off, messy bicycle_fast seed 6 raises ZeroDivisionError, with it, it doesn't; command line). Full suite: 434 passed, 1 skipped, 2 xfailed.
- Step 4. "Before" = main's perception, tracker and alerts with this branch's simulator; "after" = this branch. Every scenario, seeds 1-5, 15 fps; config none and config.yaml gave the same numbers.

  | seeds 1-5, 42 scenarios | clean before | clean after | messy before | messy after |
  |---|---|---|---|---|
  | crashes | 0 | 0 | 0 | 0 |
  | early or false "stop"s (true ttc > 2.5 s, nothing there, or forbidden) | 0 | 0 | 11 | 5 |
  | ... of them for nobody coming (person_passing, clear_after_person) | 0 | 0 | 7 | 0 |
  | "stop" repeated within 3 s | 0 | 0 | 4 | 2 |
  | late "stop"s | 1 (0.04 m) | 1 (0.04 m, the same) | 2 (0.16, 0.01 m) | 1 (0.16 m, the same) |
  | a "stop" later than before | | none | | none |

  More seeds (1-40) on the scenarios that matter (person_passing, clear_after_person, approach_person, person_walking_toward, person_stationary, bicycle_fast, step_out_25/15/side/toward; messy): early or false 100 -> 25, repeats 42 -> 18, late 10 -> 8, crashes 0 -> 0. Two runs are later than before (step_out_toward seed 12: in time by 0.20 m -> 0.04 m late; seed 40: 0.20 m in time -> 0.16 m late): there the old "stop" was in time only because a jumped box happened to look like a fast approach (seed 40: two of the track's first three boxes had jumped, so nothing can tell which box is right).
  - What was wrong, and the fixes (soundvision/tracker.py, perception.py):
    1. Size from the box height (Track.size_ttc_now, the "close and coming fast" estimate within 2.7 m) was a least-squares line through every box: one box whose top jumped made a person standing 2.2 m ahead "contact in 0.8 s". Now: a robust line (`steady_line`: the median of all slopes, then least squares through the boxes within 10% of it), and first the boxes whose top jumped are left out (`Track.steady_sizes`): height x the distance of the box's bottom edge is the same for every box of something rigid (462 for an adult in the simulator, from 6 m to 1.2 m), and a jumped top changes the height but not the bottom.
    2. The closing speed from the foot point was a least-squares line; now the median of the speeds between every two distances (Theil-Sen, `median_slope`), which one bottom-edge jump can't move far. (Least squares gave 5 fewer early "stop"s over 40 seeds but 3 more late ones, so the median stays: late is the dangerous one.)
    3. The closing speed is the mean of the foot point's and the box height's (`Track.size_closing_speed`), when the box is at least 15% of the picture high (96 px: a person within about 4.8 m): a person standing 2.6-4 m ahead of someone walking at 1.2 m/s read 1.9-3.2 m/s from the foot point alone. Close up, the height-only estimate still wins when it is sooner, so this can't delay a "stop" there. (On smaller, far boxes the height wobbles too much: at 6 m it said 10 m/s.)
    4. The smoothed distance lagged a steady approach by a frame (alpha 0.5): it now first moves on by the closing speed (`Track.add_position`), and one distance more than 25% further than expected (a bottom edge that jumped up) is left out of it, never two in a row and never a closer one. This made the "stop" at urgent_distance_m on time again (step_out_side was 1.3 cm late in 7 of 40 seeds).
    5. Tracker matching: a box with one edge jumped (same sides, same bottom or top) still matches its track, and so does a box that matches the box before the jumped one (`Tracker.update`). A lost track starts again with no history (step_out_side seed 19).
    - Tried and dropped: requiring the foot point to agree with the box height (it lags for someone stepping out, and once the jumped boxes were left out it changed nothing).
    - Simulator: messy boxes are clipped to the picture, as a real detector's are (one had y1 = -37). The clean camera is untouched.
  - Repeats: each remaining one follows an early "stop" for someone who did step into the path 2.2-2.4 m ahead (step_out_25 and step_out_side, seed 2); the simulated user doesn't stop, and the ultrasonic "stop" 2.5 s later at 0.3 m is the second. A second "stop" that close is right if the user didn't stop, so the cooldown was not lengthened.
  - The early "stop"s left: someone stepping into the path 2.4 m ahead and standing still, from the track's first three boxes. With the messy camera's 6 px wobble, three boxes can't tell them reliably from someone stepping out and walking at the user (step_out_toward, who needs "stop" at once): waiting for a fourth box would make those late in the clean camera too. For a blind user the early "stop" is the safer mistake.
  - Clean: `--sim all` 42/42 at 15 (default), 19.4 and 6.9 fps, both configs. The clean camera's numbers above are the same as before; its stop times move by a frame at most.
  - Tests: tests/test_jumped_boxes.py (8: each fix alone); tests/test_messy_scenarios.py (2, marked slow, about 2 minutes each: every scenario, seeds 1-5, clean and messy, held to the numbers above: no crash, no forbidden "stop", no "stop" later than before, no more early ones and repeats); tests/conftest.py registers the `slow` mark (CI runs it; `pytest -m "not slow"` leaves it out). tests/test_zero_ttc_crash.py and the messy crash test now say that today's fit leaves the jumped box out (with the day-one fit and no guard, the messy camera still finds the crash). Full suite: 445 passed, 1 skipped, 2 xfailed.
- Step 5. Every division and log in perception.py, tracker.py and alerts.py, and what keeps it from 0 or a negative:

  | where | what | guard |
  |---|---|---|
  | perception camera_obstacles | fwd / closing (ttc) | closing > 0.1 |
  | perception camera_obstacles | fwd / looming ttc, fwd / box-height ttc | MIN_TTC_S (PR #17) |
  | perception camera_obstacles | box width / fx | fx is the camera's, > 0 |
  | perception _track_position | the foot point's distance | NEW: the foot row is clamped to the picture (a row below it is a ray behind the feet: -0.4 to -1.1 m), and a distance that is not finite or not > 0 is no position |
  | perception camera_obstacles | the whole box | NEW: a box with a coordinate that is not a number, upside down or with no area is skipped |
  | perception add_size foot | box height x foot distance | NEW: only a finite foot distance > 0 |
  | perception ultrasonic / depth | d / speed, forward / closing, sqrt | speed > 0, closing > 0.1, a > 0 (already) |
  | tracker iou | inter / union | union > 0 (already) |
  | tracker fit_slope, steady_line, median_slope | / n, / var, / dt | >= 3 points, var >= 1e-4, dt > 1e-9 |
  | tracker steady_sizes | k / median k | k = height (>= 1 px) x foot (> 0), so the median is > 0 |
  | tracker size_ttc, looming_ttc | log(height), log(width), 1 / slope | heights and widths >= 1 px; slope > 0 |
  | tracker size_ttc_now, size_closing_speed | / slope, / value now | slope < 0; value <= 0 gives 0 / None. Can't be <= 0 any more with steady_line (the line must pass within 10% of a positive value), MIN_TTC_S stays |
  | tracker add_position | the smoothed distance moved on by closing x dt | NEW: dt at most 0.5 s and never below 0 m (after a 3 s gap it went to -0.2 m and ttc < 0) |
  | tracker matching | dist / size | size >= 1 px |
  | alerts | / (urgent_moving - blend_from), / span, / 5 | checked > first, span >= 0.1, constant |

  - tests/test_odd_boxes.py: 8 seeds x 1,500 frames of random boxes (0-5 things a frame, about 24,000 boxes): zero height or width, upside down, huge jumps of one edge (x0 to x100), off the picture, 1e12 px away, NaN and inf, a pixel; the same time stamp twice, time going back, gaps of 0.5-3 s; camera pitch 0, 16, 40 and -10 degrees. camera_obstacles and AlertEngine.update must not raise, and every obstacle has finite numbers and ttc >= 0. It found the two NEW negative-distance cases above (both gave ttc < 0, no exception).
  - The guards change no simulated result: seeds 1-5, every scenario, clean and messy, identical before and after them.
  - Full suite: 453 passed, 1 skipped, 2 xfailed.
- Step 6. The report. Every scenario (42), seeds 1-5, 15 fps; config none and config.yaml give the same numbers. "Day one" = the code before PR #17 (90dc9c4), "main" = bd22394, both with this branch's simulator.

  | | clean, day one | clean, main | clean, now | messy, day one | messy, main | messy, now |
  |---|---|---|---|---|---|---|
  | crashes (all scenarios, seeds 1-5) | 0 | 0 | 0 | 0 | 0 | 0 |
  | crashes (bicycle_fast, seeds 1-200) | 0 | 0 | 0 | 5 | 0 | 0 |
  | early or false "stop"s | 0 | 0 | 0 | 11 | 11 | 5 |
  | ... for nobody coming (person_passing, clear_after_person) | 0 | 0 | 0 | 7 | 7 | 0 |
  | "stop" repeated within 3 s | 0 | 0 | 0 | 4 | 4 | 2 |
  | late "stop"s | 1 (0.04 m) | 1 (0.04 m) | 1 (0.04 m) | 2 (0.16, 0.01 m) | 2 (0.16, 0.01 m) | 1 (0.16 m) |
  | a "stop" later than main | | | none | | | none |

  Seeds 1-40, the ten scenarios that matter, messy: early or false 100 -> 25, repeats 42 -> 18, late 10 -> 8, crashes 0 -> 0; 2 runs later than main (see step 4). `--sim all --camera messy` (seed 1): 42/42, now a CI step too.
  - The remaining late ones: clean step_out_toward seed 2 (0.04 m, as on main) and messy step_out_toward seed 3 (0.16 m, as on main: the detector misses the person for two frames running as they step into the path).
  - Tests: 455 (453 passed, 1 skipped, 2 xfailed), 41 more than main's 414. README: --save-boxes, box_noise.py, --camera messy and --seed, `pytest -m "not slow"`.
  - PR opened (not merged).
