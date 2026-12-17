# Timing tool: progress

This file lets any session carry on where the last one stopped. Start at the
first unticked item; don't redo ticked ones. After each item: tick it, add one
line saying what was done, commit, push.

## Task (as given)

TASK: Build a timing tool for SoundVision (repo JeremiahYao/soundvision). It measures how long each step of the pipeline takes for every frame on the Raspberry Pi 5 + AI HAT+. We will run it the day the Pi arrives to decide whether a C++ rewrite is worth it. Python only: do NOT write any C++.

STEP 0 - RESUME CHECK (do this first, every time you start or are told to continue)
- Fetch the repo. If branch `timing-tool` exists and has `docs/timing_tool_progress.md`, check out that branch, read the file, and carry on from the first unticked item. Do not redo ticked items.
- If not, create `timing-tool` from main and create `docs/timing_tool_progress.md` containing this whole task text plus the checklist below, all unticked. Commit and push.
- After finishing EACH checklist item: tick it, add one line saying what you did, commit, push. Never have more than one item's work uncommitted. If you get cut off (credits run out), the next session must be able to carry on from this file alone.

RULES
- Do not change detection, tracking, distances, alert rules, thresholds or config defaults. With timing off, everything behaves exactly as before.
- Do not touch casing/.
- No new heavy dependencies.

When everything is ticked, finish with a short plain-English message for a student: what you built, the exact commands to run on the Pi on day one, and how to read the table.

## Checklist

- [ ] 1. Map the time. Read pipeline.py, detector.py, hailo_runtime.py, depth.py, capture.py, app.py, live.py, fakes.py. Write a short map in the progress file of every stage a frame goes through and which parts run on the AI chip vs in Python.
- [ ] 2. Stage timer. Add soundvision/timing.py: a small timer using time.perf_counter that records named stages per frame. OFF by default. When off it must cost nothing and change nothing. When on, overhead under 0.5 ms per frame.
- [ ] 3. Wire it in. Time these stages separately for each frame:
    - frame age: from when the camera captured the frame (capture.py timestamps) to when step() starts
    - detector, split into 3: prep (resize/convert, Python), AI chip (only the Hailo infer call), after-processing (decoding boxes and masks, NMS, Python)
    - traffic-light zoom (second detector call, if it runs), split the same way
    - tracker; depth (geometry mode, or hailo mode split into prep / AI chip / after-processing); ultrasonic + radar reads; scene build; traffic light module; ground patterns module; monitors; alert engine; audio hand-off (only the time to hand the sound over, not playback)
    - total step time, and loop time between frames (gives FPS)
- [ ] 4. tools/time_pipeline.py. Runs the real pipeline and writes results.
    - Options: --seconds (default 180), --video FILE (same footage every run, for fair before/after comparisons), --depth geometry|hailo, --laptop (no Pi, for testing now), --out FOLDER (default logs/timing/), --compare A.csv B.csv (two runs side by side).
    - Throw away the first 30 frames (warm-up).
    - Save one CSV row per frame, plus a summary.md.
    - Summary table: each stage's mean, median, 95th percentile and max in ms, and % of frame time. Group totals: AI chip, Python, waiting for camera. FPS (average and worst 1%). Photo-to-sound time (frame age + step time; say clearly that headphone/sound-card delay is not included).
    - One plain-English verdict line: "Python code takes X% of each frame. Even an infinitely fast C++ rewrite could save at most Y ms per frame (from A fps to B fps)."
    - Flag in the summary if FPS < 10 or photo-to-sound > 0.5 s (our design targets).
    - Also record: Pi model, CPU temperature at start and end, `vcgencmd get_throttled`, git commit, depth mode, config used, duration, so the run can be repeated. Skip Pi-only items gracefully on a laptop.
- [ ] 5. Simulator speed. The simulator assumes 15 frames/s (SimSpecs.process_fps). run_scenario() already takes fps. Add a command-line flag so it can be run at the measured speed, e.g. `python -m soundvision --sim all --fps 12.3`. Do not change the default 15. The timing summary must print this exact command with the measured FPS filled in.
- [ ] 6. Tests: tests/test_timing.py.
    - Run a sim scenario with timing on and off: the alerts, their times and the distances must be identical.
    - Stage times add up to no more than the total.
    - CSV has the expected columns; the summary maths is right on a small made-up CSV.
    - The tool runs end to end for a few seconds without any hardware (fakes or laptop mode).
- [ ] 7. README: add a short section "Measuring speed on the Pi" in plain English: the exact commands for day one (one run on the camera, one on a recorded video, geometry and hailo modes), how to read the table, and how to rerun the simulator at the measured FPS.
- [ ] 8. Run the whole existing test suite: everything must pass. Open a PR to main titled "Timing tool: measure each pipeline step on the Pi". Do not merge it.

## Log

