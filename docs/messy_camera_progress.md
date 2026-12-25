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
- [ ] 4. All scenarios, seeds 1-5, clean and messy: fix false stops for people walking past and repeated stops, no stop late; both modes in the tests.
- [ ] 5. Crash-proofing guards + random odd-box test.
- [ ] 6. Report table, full test count, PR.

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
