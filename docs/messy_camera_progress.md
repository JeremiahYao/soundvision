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
- [ ] 2. tools/box_noise.py, tested on a made-up boxes.csv.
- [ ] 3. Messy camera in the simulator (SimSpecs, --camera messy); clean unchanged.
- [ ] 4. All scenarios, seeds 1-5, clean and messy: fix false stops for people walking past and repeated stops, no stop late; both modes in the tests.
- [ ] 5. Crash-proofing guards + random odd-box test.
- [ ] 6. Report table, full test count, PR.

## Log

- Started from main at bd22394 (PR #17 merged).
- Step 1: `python tools/time_pipeline.py --save-boxes` writes boxes.csv in the run folder (`BoxRecorder`, a run_live hook). Columns: t_s (seconds from the first frame), frame, track_id, class_id, label, score, x1, y1, x2, y2 (pixels). One row per detection with the track it was matched to; a frame with no detection gets one row with only t_s and frame, so a missed frame shows. Every frame, warm-up included. tests/test_box_tools.py: 2 tests (a fake detector with a person and a chair that comes every other frame: every frame present, empty rows, one track per object, two rows for a frame with two boxes; no file without the flag). Full suite: 418 passed, 1 skipped, 2 xfailed.
